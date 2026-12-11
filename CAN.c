#include "CAN.h"

#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

static const char *TAG = "CAN";

/** ハードウェアTXスロット分の上乗せ（HWバッファ + キュー全体を賄う） */
#define CAN_EXTRA_TX_POOL_SLOTS     (4U)

typedef struct {
    twai_frame_t twai_frame; /**< 必ず先頭メンバにする（on_tx_done でポインタ復元するため） */
    uint8_t data[CAN_MAX_DATA_LEN];
} can_tx_slot_t;

struct can_ctx_s {
    twai_node_handle_t node;
    SemaphoreHandle_t node_mutex;

    /* TX リソース */
    bool listen_only;
    QueueHandle_t free_slot_queue;
    can_tx_slot_t *slot_pool;
    uint32_t pool_size;
    uint32_t tx_queue_depth;
    atomic_uint_fast32_t tx_success_count;
    atomic_uint_fast32_t tx_fail_count;

    /* RX リソース */
    QueueHandle_t rx_queue;
    SemaphoreHandle_t rx_notify_sem; /**< Dual CAN 統合受信待機用の通知セマフォ (単独利用時は NULL) */
    bool managed_by_dual;            /**< true: can_dual_init() 配下で管理されている */
    bool overwrite_on_full;
    atomic_bool rx_enabled;
    atomic_uint_fast32_t rx_count;
    atomic_uint_fast32_t rx_drop_count;
};

struct can_dual_ctx_s {
    struct can_ctx_s *bus[CAN_BUS_COUNT];
    SemaphoreHandle_t rx_notify_sem;
    atomic_uint_fast32_t next_rx_bus;
};

static bool IRAM_ATTR can_on_tx_done(twai_node_handle_t handle,
                                     const twai_tx_done_event_data_t *edata,
                                     void *user_ctx)
{
    (void)handle;
    struct can_ctx_s *ctx = (struct can_ctx_s *)user_ctx;
    BaseType_t higher_prio_woken = pdFALSE;

    if (edata->is_tx_success) {
        atomic_fetch_add_explicit(&ctx->tx_success_count, 1, memory_order_relaxed);
    } else {
        atomic_fetch_add_explicit(&ctx->tx_fail_count, 1, memory_order_relaxed);
    }

    if (edata->done_tx_frame != NULL && ctx->free_slot_queue != NULL) {
        can_tx_slot_t *slot = (can_tx_slot_t *)edata->done_tx_frame;
        xQueueSendFromISR(ctx->free_slot_queue, &slot, &higher_prio_woken);
    }

    return (higher_prio_woken == pdTRUE);
}

static bool IRAM_ATTR can_on_rx_done(twai_node_handle_t handle,
                                     const twai_rx_done_event_data_t *edata,
                                     void *user_ctx)
{
    (void)edata;
    struct can_ctx_s *ctx = (struct can_ctx_s *)user_ctx;
    BaseType_t higher_prio_woken = pdFALSE;

    uint8_t raw_buf[CAN_MAX_DATA_LEN] = {0};
    twai_frame_t raw_frame = {
        .buffer = raw_buf,
        .buffer_len = sizeof(raw_buf),
    };

    if (twai_node_receive_from_isr(handle, &raw_frame) != ESP_OK) {
        return false;
    }

    if (!atomic_load_explicit(&ctx->rx_enabled, memory_order_relaxed)) {
        return false;
    }

    /* 拡張IDは使用しないため、全受信モード等でも必ず除外する */
    if (raw_frame.header.ide) {
        return false;
    }

    uint16_t len = twaifd_dlc2len(raw_frame.header.dlc);
    if (len > CAN_MAX_DATA_LEN) {
        len = CAN_MAX_DATA_LEN;
    }

    can_frame_t msg = {
        .id = (uint16_t)(raw_frame.header.id & CAN_STD_ID_MAX),
        .len = (uint8_t)len,
        .priority = 0,
        .rtr = (raw_frame.header.rtr != 0),
        .timestamp_us = raw_frame.header.timestamp,
    };
    if (!msg.rtr && len > 0) {
        memcpy(msg.data, raw_buf, len);
    }

    bool enqueued = false;
    if (xQueueSendFromISR(ctx->rx_queue, &msg, &higher_prio_woken) == pdTRUE) {
        atomic_fetch_add_explicit(&ctx->rx_count, 1, memory_order_relaxed);
        enqueued = true;
    } else if (ctx->overwrite_on_full) {
        /* リアルタイム優先: 最古フレームを破棄して最新フレームを格納 */
        can_frame_t discarded;
        (void)xQueueReceiveFromISR(ctx->rx_queue, &discarded, &higher_prio_woken);
        if (xQueueSendFromISR(ctx->rx_queue, &msg, &higher_prio_woken) == pdTRUE) {
            atomic_fetch_add_explicit(&ctx->rx_count, 1, memory_order_relaxed);
            enqueued = true;
        }
        atomic_fetch_add_explicit(&ctx->rx_drop_count, 1, memory_order_relaxed);
    } else {
        atomic_fetch_add_explicit(&ctx->rx_drop_count, 1, memory_order_relaxed);
    }

    if (enqueued && ctx->rx_notify_sem != NULL) {
        (void)xSemaphoreGiveFromISR(ctx->rx_notify_sem, &higher_prio_woken);
    }

    return (higher_prio_woken == pdTRUE);
}

static bool IRAM_ATTR can_on_error(twai_node_handle_t handle,
                                   const twai_error_event_data_t *edata,
                                   void *user_ctx)
{
    (void)handle;
    (void)edata;
    (void)user_ctx;
    return false;
}

static esp_err_t validate_tx_frame(const can_frame_t *frame)
{
    if (frame == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (frame->id > CAN_STD_ID_MAX) {
        ESP_LOGE(TAG, "Invalid standard ID: 0x%X (max 0x%X, extended ID not supported)",
                 frame->id, CAN_STD_ID_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    if (frame->len > CAN_MAX_DATA_LEN) {
        ESP_LOGE(TAG, "Invalid data length: %u (max %u)", frame->len, CAN_MAX_DATA_LEN);
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

static esp_err_t validate_filter(const can_filter_config_t *filter)
{
    if (filter == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    switch (filter->mode) {
    case CAN_FILTER_ACCEPT_ALL:
    case CAN_FILTER_NONE:
        return ESP_OK;

    case CAN_FILTER_SINGLE:
        if (filter->id1 > CAN_STD_ID_MAX || filter->mask1 > CAN_STD_ID_MASK) {
            ESP_LOGE(TAG, "Invalid SINGLE filter id1=0x%X mask1=0x%X (std 11-bit max 0x%X)",
                     filter->id1, filter->mask1, CAN_STD_ID_MAX);
            return ESP_ERR_INVALID_ARG;
        }
        return ESP_OK;

    case CAN_FILTER_DUAL:
        if (filter->id1 > CAN_STD_ID_MAX || filter->mask1 > CAN_STD_ID_MASK ||
            filter->id2 > CAN_STD_ID_MAX || filter->mask2 > CAN_STD_ID_MASK) {
            ESP_LOGE(TAG, "Invalid DUAL filter id1=0x%X mask1=0x%X id2=0x%X mask2=0x%X (std 11-bit max 0x%X)",
                     filter->id1, filter->mask1, filter->id2, filter->mask2, CAN_STD_ID_MAX);
            return ESP_ERR_INVALID_ARG;
        }
        return ESP_OK;

    default:
        ESP_LOGE(TAG, "Unknown filter mode: %d", (int)filter->mode);
        return ESP_ERR_INVALID_ARG;
    }
}

/**
 * @brief ノード停止状態でハードウェア受信フィルタを適用する
 */
static esp_err_t apply_filter_stopped(struct can_ctx_s *ctx, const can_filter_config_t *filter)
{
    twai_mask_filter_config_t filter0 = {0};

    switch (filter->mode) {
    case CAN_FILTER_NONE:
        atomic_store_explicit(&ctx->rx_enabled, false, memory_order_relaxed);
        filter0.id = UINT32_MAX;
        filter0.mask = UINT32_MAX;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 0, &filter0), TAG, "config NONE filter failed");
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 1, &filter0), TAG, "disable filter 1 failed");
#endif
        return ESP_OK;

    case CAN_FILTER_ACCEPT_ALL:
        atomic_store_explicit(&ctx->rx_enabled, true, memory_order_relaxed);
        filter0.id = 0;
        filter0.mask = 0;
        filter0.is_ext = false;
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 0, &filter0), TAG, "config ACCEPT_ALL filter failed");
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        {
            twai_mask_filter_config_t disable_cfg = {
                .id = UINT32_MAX,
                .mask = UINT32_MAX,
            };
            ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 1, &disable_cfg), TAG, "disable filter 1 failed");
        }
#endif
        return ESP_OK;

    case CAN_FILTER_SINGLE:
        atomic_store_explicit(&ctx->rx_enabled, true, memory_order_relaxed);
        filter0.id = filter->id1;
        filter0.mask = filter->mask1;
        filter0.is_ext = false;
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 0, &filter0), TAG, "config SINGLE filter failed");
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        {
            twai_mask_filter_config_t disable_cfg = {
                .id = UINT32_MAX,
                .mask = UINT32_MAX,
            };
            ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 1, &disable_cfg), TAG, "disable filter 1 failed");
        }
#endif
        return ESP_OK;

    case CAN_FILTER_DUAL:
        atomic_store_explicit(&ctx->rx_enabled, true, memory_order_relaxed);
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        filter0.id = filter->id1;
        filter0.mask = filter->mask1;
        filter0.is_ext = false;
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 0, &filter0), TAG, "config DUAL filter 0 failed");

        {
            twai_mask_filter_config_t filter1 = {
                .id = filter->id2,
                .mask = filter->mask2,
                .is_ext = false,
                .no_fd = true,
            };
            ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 1, &filter1), TAG, "config DUAL filter 1 failed");
        }
#else
        /* Classic TWAI（ESP32 / ESP32-C3 / S3 / C6 等）は 16bit Dual Filter モードを使用 */
        filter0 = twai_make_dual_filter(filter->id1, filter->mask1, filter->id2, filter->mask2, false);
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(ctx->node, 0, &filter0), TAG, "config DUAL filter failed");
#endif
        return ESP_OK;

    default:
        return ESP_ERR_INVALID_ARG;
    }
}

/**
 * Bus-Off 発生時にハードウェア内送信中だったスロットが on_tx_done 経由で返却されない場合がある。
 * node_mutex 保持中かつドライバが完全にアイドルであれば全スロットを非ブロッキングで再構築する。
 */
static void reclaim_slots_if_driver_idle(struct can_ctx_s *ctx)
{
    if (ctx->free_slot_queue == NULL || uxQueueMessagesWaiting(ctx->free_slot_queue) == ctx->pool_size) {
        return;
    }
    if (twai_node_transmit_wait_all_done(ctx->node, 0) == ESP_OK) {
        xQueueReset(ctx->free_slot_queue);
        for (uint32_t i = 0; i < ctx->pool_size; i++) {
            can_tx_slot_t *slot = &ctx->slot_pool[i];
            xQueueSend(ctx->free_slot_queue, &slot, 0);
        }
    }
}

static esp_err_t enqueue_single_frame_nowait_locked(struct can_ctx_s *ctx,
                                                    const can_frame_t *frame)
{
    if (uxQueueMessagesWaiting(ctx->free_slot_queue) == 0) {
        reclaim_slots_if_driver_idle(ctx);
    }

    can_tx_slot_t *slot = NULL;
    if (xQueueReceive(ctx->free_slot_queue, &slot, 0) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    memset(&slot->twai_frame, 0, sizeof(slot->twai_frame));
    slot->twai_frame.header.id = frame->id;
    slot->twai_frame.header.dlc = frame->len;
    slot->twai_frame.header.ide = 0; /* 標準11bit ID固定 */
    slot->twai_frame.header.rtr = frame->rtr ? 1 : 0;
    slot->twai_frame.header.fdf = 0; /* Classic CAN固定 */
    slot->twai_frame.tx_queue_priority = frame->priority;

    if (!frame->rtr && frame->len > 0) {
        memcpy(slot->data, frame->data, frame->len);
        slot->twai_frame.buffer = slot->data;
        slot->twai_frame.buffer_len = frame->len;
    } else {
        slot->twai_frame.buffer = slot->data;
        slot->twai_frame.buffer_len = 0;
    }

    esp_err_t err = twai_node_transmit(ctx->node, &slot->twai_frame, 0);
    if (err != ESP_OK) {
        xQueueSend(ctx->free_slot_queue, &slot, 0);
        return err;
    }

    return ESP_OK;
}

static TickType_t ms_to_ticks(uint32_t timeout_ms)
{
    if (timeout_ms == 0U) {
        return 0;
    }
    if (timeout_ms == CAN_WAIT_FOREVER) {
        return portMAX_DELAY;
    }
    uint64_t ticks64 = ((uint64_t)timeout_ms * (uint64_t)configTICK_RATE_HZ + 999ULL) / 1000ULL;
    if (ticks64 >= (uint64_t)portMAX_DELAY) {
        return portMAX_DELAY - 1;
    }
    return (TickType_t)ticks64;
}

static esp_err_t can_init_internal(const can_config_t *config,
                                   SemaphoreHandle_t rx_notify_sem,
                                   bool managed_by_dual,
                                   can_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config != NULL && out_handle != NULL, ESP_ERR_INVALID_ARG, TAG, "config or out_handle is NULL");
    ESP_RETURN_ON_FALSE(config->bitrate > 0, ESP_ERR_INVALID_ARG, TAG, "bitrate must be > 0");
    ESP_RETURN_ON_FALSE(config->fail_retry_cnt >= -1 && config->fail_retry_cnt <= 15,
                        ESP_ERR_INVALID_ARG, TAG, "fail_retry_cnt out of range [-1, 15]");
    ESP_RETURN_ON_ERROR(validate_filter(&config->filter), TAG, "Invalid filter config");

    esp_err_t ret = ESP_OK;
    struct can_ctx_s *ctx = calloc(1, sizeof(struct can_ctx_s));
    ESP_RETURN_ON_FALSE(ctx != NULL, ESP_ERR_NO_MEM, TAG, "Failed to allocate context");

    ctx->listen_only = config->listen_only;
    ctx->overwrite_on_full = config->overwrite_on_full;
    ctx->rx_notify_sem = rx_notify_sem;
    ctx->managed_by_dual = managed_by_dual;

    ctx->node_mutex = xSemaphoreCreateMutex();
    ESP_GOTO_ON_FALSE(ctx->node_mutex != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create node mutex");

    uint32_t rx_depth = (config->rx_queue_depth > 0) ? config->rx_queue_depth : CAN_DEFAULT_RX_QUEUE_DEPTH;
    ctx->rx_queue = xQueueCreate(rx_depth, sizeof(can_frame_t));
    ESP_GOTO_ON_FALSE(ctx->rx_queue != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create RX queue");

    uint32_t tx_depth = 0;
    if (!config->listen_only) {
        tx_depth = (config->tx_queue_depth > 0) ? config->tx_queue_depth : CAN_DEFAULT_TX_QUEUE_DEPTH;
        ctx->tx_queue_depth = tx_depth;
        ctx->pool_size = tx_depth + CAN_EXTRA_TX_POOL_SLOTS;

        ctx->slot_pool = calloc(ctx->pool_size, sizeof(can_tx_slot_t));
        ESP_GOTO_ON_FALSE(ctx->slot_pool != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to allocate TX slot pool");

        ctx->free_slot_queue = xQueueCreate(ctx->pool_size, sizeof(can_tx_slot_t *));
        ESP_GOTO_ON_FALSE(ctx->free_slot_queue != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create TX slot queue");

        for (uint32_t i = 0; i < ctx->pool_size; i++) {
            can_tx_slot_t *slot = &ctx->slot_pool[i];
            xQueueSend(ctx->free_slot_queue, &slot, 0);
        }
    }

    twai_onchip_node_config_t node_cfg = {
        .io_cfg = {
            .tx = config->tx_gpio,
            .rx = config->rx_gpio,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing = {
            .bitrate = config->bitrate,
        },
        .timestamp_resolution_hz = config->enable_timestamp ? 1000000U : 0U,
        .fail_retry_cnt = config->fail_retry_cnt,
        .tx_queue_depth = tx_depth,
        .flags = {
            .enable_self_test = config->enable_self_test ? 1 : 0,
            .enable_loopback = config->enable_loopback ? 1 : 0,
            .enable_listen_only = config->listen_only ? 1 : 0,
            .no_receive_rtr = config->no_receive_rtr ? 1 : 0,
        },
    };

    ESP_GOTO_ON_ERROR(twai_new_node_onchip(&node_cfg, &ctx->node), err, TAG, "twai_new_node_onchip failed");
    ESP_GOTO_ON_ERROR(apply_filter_stopped(ctx, &config->filter), err, TAG, "apply_filter failed");

    twai_event_callbacks_t cbs = {
        .on_tx_done = config->listen_only ? NULL : can_on_tx_done,
        .on_rx_done = can_on_rx_done,
        .on_error = can_on_error,
    };
    ESP_GOTO_ON_ERROR(twai_node_register_event_callbacks(ctx->node, &cbs, ctx), err, TAG, "register callbacks failed");
    ESP_GOTO_ON_ERROR(twai_node_enable(ctx->node), err, TAG, "twai_node_enable failed");

    *out_handle = ctx;
    return ESP_OK;

err:
    if (ctx->node != NULL) {
        twai_node_delete(ctx->node);
    }
    if (ctx->free_slot_queue != NULL) {
        vQueueDelete(ctx->free_slot_queue);
    }
    if (ctx->rx_queue != NULL) {
        vQueueDelete(ctx->rx_queue);
    }
    if (ctx->node_mutex != NULL) {
        vSemaphoreDelete(ctx->node_mutex);
    }
    free(ctx->slot_pool);
    free(ctx);
    return ret;
}

static esp_err_t can_deinit_internal(can_handle_t handle, bool allow_managed)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(allow_managed || !handle->managed_by_dual, ESP_ERR_INVALID_STATE, TAG,
                        "Bus is managed by Dual CAN; call can_dual_deinit() instead");

    esp_err_t err = twai_node_disable(handle->node);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "twai_node_disable returned %s", esp_err_to_name(err));
    }
    ESP_RETURN_ON_ERROR(twai_node_delete(handle->node), TAG, "twai_node_delete failed");

    if (handle->free_slot_queue != NULL) {
        vQueueDelete(handle->free_slot_queue);
    }
    if (handle->rx_queue != NULL) {
        vQueueDelete(handle->rx_queue);
    }
    if (handle->node_mutex != NULL) {
        vSemaphoreDelete(handle->node_mutex);
    }
    free(handle->slot_pool);
    free(handle);
    return ESP_OK;
}

esp_err_t can_init(const can_config_t *config, can_handle_t *out_handle)
{
    return can_init_internal(config, NULL, false, out_handle);
}

esp_err_t can_deinit(can_handle_t handle)
{
    return can_deinit_internal(handle, false);
}

esp_err_t can_send_frame(can_handle_t handle, const can_frame_t *frame)
{
    ESP_RETURN_ON_FALSE(handle != NULL && frame != NULL, ESP_ERR_INVALID_ARG, TAG, "handle or frame is NULL");
    return can_send_multi(handle, frame, 1);
}

esp_err_t can_send_data(can_handle_t handle, uint16_t id, const uint8_t *data, uint8_t len)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(len <= CAN_MAX_DATA_LEN, ESP_ERR_INVALID_ARG, TAG, "len > 8");
    ESP_RETURN_ON_FALSE(len == 0 || data != NULL, ESP_ERR_INVALID_ARG, TAG, "data is NULL while len > 0");

    can_frame_t frame = {
        .id = id,
        .len = len,
        .priority = 0,
        .rtr = false,
        .timestamp_us = 0,
    };
    if (len > 0) {
        memcpy(frame.data, data, len);
    }
    return can_send_multi(handle, &frame, 1);
}

esp_err_t can_send_multi(can_handle_t handle, const can_frame_t *frames, size_t count)
{
    ESP_RETURN_ON_FALSE(handle != NULL && frames != NULL && count > 0,
                        ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
    if (handle->listen_only) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    /* 1フレームも投入する前に全フレームの妥当性をチェック */
    for (size_t i = 0; i < count; i++) {
        ESP_RETURN_ON_ERROR(validate_tx_frame(&frames[i]), TAG, "Frame[%u] validation failed", (unsigned)i);
    }

    if (xSemaphoreTake(handle->node_mutex, 0) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /*
     * 投入前に Bus-Off とキュー空き数を事前チェックする:
     * - 過負荷時の esp_driver_twai 内部 ESP_LOGE("tx queue full") スパムによる CPU 占有を防止
     * - 複数 ID バッチが途中まで投入される（部分送信）のを防止
     */
    twai_node_status_t status = {0};
    esp_err_t info_err = twai_node_get_info(handle->node, &status, NULL);
    if (info_err != ESP_OK) {
        xSemaphoreGive(handle->node_mutex);
        return info_err;
    }
    if (status.state == TWAI_ERROR_BUS_OFF) {
        xSemaphoreGive(handle->node_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    if (count <= handle->tx_queue_depth) {
        if (status.tx_queue_remaining < count) {
            xSemaphoreGive(handle->node_mutex);
            return ESP_ERR_TIMEOUT;
        }
    } else if (status.tx_queue_remaining == 0) {
        xSemaphoreGive(handle->node_mutex);
        return ESP_ERR_TIMEOUT;
    }

    if (uxQueueMessagesWaiting(handle->free_slot_queue) < count) {
        reclaim_slots_if_driver_idle(handle);
        if (count <= handle->pool_size && uxQueueMessagesWaiting(handle->free_slot_queue) < count) {
            xSemaphoreGive(handle->node_mutex);
            return ESP_ERR_TIMEOUT;
        }
    }

    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < count; i++) {
        ret = enqueue_single_frame_nowait_locked(handle, &frames[i]);
        if (ret != ESP_OK) {
            break;
        }
    }

    xSemaphoreGive(handle->node_mutex);
    return ret;
}

esp_err_t can_frame_pack_raw(can_frame_t *out_frame, uint16_t id, const void *data, size_t len)
{
    ESP_RETURN_ON_FALSE(out_frame != NULL, ESP_ERR_INVALID_ARG, TAG, "out_frame is NULL");
    ESP_RETURN_ON_FALSE(id <= CAN_STD_ID_MAX, ESP_ERR_INVALID_ARG, TAG,
                        "Invalid standard ID: 0x%X (max 0x%X)", id, CAN_STD_ID_MAX);
    ESP_RETURN_ON_FALSE(len <= CAN_MAX_DATA_LEN, ESP_ERR_INVALID_ARG, TAG,
                        "Payload size %u exceeds max %u", (unsigned)len, CAN_MAX_DATA_LEN);
    ESP_RETURN_ON_FALSE(len == 0U || data != NULL, ESP_ERR_INVALID_ARG, TAG,
                        "data is NULL while len > 0");

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->id = id;
    out_frame->len = (uint8_t)len;
    if (len > 0U) {
        memcpy(out_frame->data, data, len);
    }
    return ESP_OK;
}

esp_err_t can_frame_unpack_raw(const can_frame_t *frame, void *out_data, size_t expected_len)
{
    ESP_RETURN_ON_FALSE(frame != NULL, ESP_ERR_INVALID_ARG, TAG, "frame is NULL");
    ESP_RETURN_ON_FALSE(expected_len <= CAN_MAX_DATA_LEN, ESP_ERR_INVALID_ARG, TAG,
                        "Expected size %u exceeds max %u", (unsigned)expected_len, CAN_MAX_DATA_LEN);
    ESP_RETURN_ON_FALSE(expected_len == 0U || out_data != NULL, ESP_ERR_INVALID_ARG, TAG,
                        "out_data is NULL while expected_len > 0");

    if (frame->rtr) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((size_t)frame->len != expected_len) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (expected_len > 0U) {
        memcpy(out_data, frame->data, expected_len);
    }
    return ESP_OK;
}

esp_err_t can_send_struct_raw(can_handle_t handle, uint16_t id, const void *data, size_t len)
{
    ESP_RETURN_ON_FALSE(len <= CAN_MAX_DATA_LEN, ESP_ERR_INVALID_ARG, TAG,
                        "Struct size %u exceeds max %u", (unsigned)len, CAN_MAX_DATA_LEN);
    return can_send_data(handle, id, (const uint8_t *)data, (uint8_t)len);
}

esp_err_t can_receive_struct_wait_raw(can_handle_t handle, uint16_t *out_id,
                                      void *out_data, size_t expected_len,
                                      uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(expected_len <= CAN_MAX_DATA_LEN, ESP_ERR_INVALID_ARG, TAG,
                        "Expected size %u exceeds max %u", (unsigned)expected_len, CAN_MAX_DATA_LEN);
    ESP_RETURN_ON_FALSE(expected_len == 0U || out_data != NULL, ESP_ERR_INVALID_ARG, TAG,
                        "out_data is NULL while expected_len > 0");

    can_frame_t frame = {0};
    esp_err_t err = can_receive_wait(handle, &frame, timeout_ms);
    if (err != ESP_OK) {
        return err;
    }
    if (out_id != NULL) {
        *out_id = frame.id;
    }
    return can_frame_unpack_raw(&frame, out_data, expected_len);
}

esp_err_t can_receive_wait(can_handle_t handle, can_frame_t *out_frame, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL && out_frame != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    TickType_t wait_ticks = ms_to_ticks(timeout_ms);
    if (xQueueReceive(handle->rx_queue, out_frame, wait_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t can_receive_clear_queue(can_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    xQueueReset(handle->rx_queue);
    return ESP_OK;
}

esp_err_t can_reconfig_filter(can_handle_t handle, const can_filter_config_t *filter)
{
    ESP_RETURN_ON_FALSE(handle != NULL && filter != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
    ESP_RETURN_ON_ERROR(validate_filter(filter), TAG, "Invalid filter config");

    if (xSemaphoreTake(handle->node_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    esp_err_t ret = twai_node_disable(handle->node);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        xSemaphoreGive(handle->node_mutex);
        return ret;
    }

    ret = apply_filter_stopped(handle, filter);
    esp_err_t en_err = twai_node_enable(handle->node);
    xSemaphoreGive(handle->node_mutex);

    if (ret != ESP_OK) {
        return ret;
    }
    return en_err;
}

esp_err_t can_recover(can_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    return twai_node_recover(handle->node);
}

esp_err_t can_get_status(can_handle_t handle, can_status_t *out_status)
{
    ESP_RETURN_ON_FALSE(handle != NULL && out_status != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    twai_node_status_t status = {};
    twai_node_record_t record = {};
    ESP_RETURN_ON_ERROR(twai_node_get_info(handle->node, &status, &record), TAG, "twai_node_get_info failed");

    out_status->state = status.state;
    out_status->tx_error_count = status.tx_error_count;
    out_status->rx_error_count = status.rx_error_count;
    out_status->tx_queue_remaining = status.tx_queue_remaining;
    out_status->rx_queue_waiting = (uint32_t)uxQueueMessagesWaiting(handle->rx_queue);
    out_status->bus_err_count = record.bus_err_num;
    out_status->tx_success_count = (uint32_t)atomic_load_explicit(&handle->tx_success_count, memory_order_relaxed);
    out_status->tx_fail_count = (uint32_t)atomic_load_explicit(&handle->tx_fail_count, memory_order_relaxed);
    out_status->rx_count = (uint32_t)atomic_load_explicit(&handle->rx_count, memory_order_relaxed);
    out_status->rx_drop_count = (uint32_t)atomic_load_explicit(&handle->rx_drop_count, memory_order_relaxed);
    return ESP_OK;
}

/* ============================================================================
 * Dual CAN 実装
 * ============================================================================ */

static bool is_valid_dual_bus_id(can_bus_id_t bus_id)
{
    return (bus_id == CAN_BUS_0 || bus_id == CAN_BUS_1);
}

#if CAN_DUAL_SUPPORTED
static esp_err_t validate_dual_gpio_pins(const can_dual_config_t *config)
{
    const can_config_t *b0 = &config->bus[CAN_BUS_0];
    const can_config_t *b1 = &config->bus[CAN_BUS_1];

    /* 同一バス内での TX/RX 重複チェック（セルフテスト / ループバック単体試験は許容） */
    for (int i = 0; i < CAN_BUS_COUNT; i++) {
        const can_config_t *b = &config->bus[i];
        if (b->tx_gpio != GPIO_NUM_NC && b->rx_gpio != GPIO_NUM_NC &&
            b->tx_gpio == b->rx_gpio && !b->enable_self_test && !b->enable_loopback) {
            ESP_LOGE(TAG, "Dual CAN bus %d has identical TX and RX GPIO (%d)", i, (int)b->tx_gpio);
            return ESP_ERR_INVALID_ARG;
        }
    }

    /* バス0 と バス1 間の GPIO ピン衝突チェック */
    const gpio_num_t pins0[2] = { b0->tx_gpio, b0->rx_gpio };
    const gpio_num_t pins1[2] = { b1->tx_gpio, b1->rx_gpio };
    for (int i = 0; i < 2; i++) {
        if (pins0[i] == GPIO_NUM_NC) {
            continue;
        }
        for (int j = 0; j < 2; j++) {
            if (pins1[j] == GPIO_NUM_NC) {
                continue;
            }
            if (pins0[i] == pins1[j]) {
                ESP_LOGE(TAG, "Dual CAN GPIO conflict: pin %d is assigned to both CAN_BUS_0 and CAN_BUS_1",
                         (int)pins0[i]);
                return ESP_ERR_INVALID_ARG;
            }
        }
    }
    return ESP_OK;
}
#endif

static bool can_dual_try_pop_any(struct can_dual_ctx_s *dual, can_bus_id_t *out_bus, can_frame_t *out_frame)
{
    uint32_t start = atomic_fetch_add_explicit(&dual->next_rx_bus, 1, memory_order_relaxed) & 1U;
    for (uint32_t offset = 0; offset < CAN_BUS_COUNT; offset++) {
        uint32_t idx = (start + offset) & 1U;
        if (xQueueReceive(dual->bus[idx]->rx_queue, out_frame, 0) == pdTRUE) {
            if (out_bus != NULL) {
                *out_bus = (can_bus_id_t)idx;
            }
            return true;
        }
    }
    return false;
}

esp_err_t can_dual_init(const can_dual_config_t *config, can_dual_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config != NULL && out_handle != NULL, ESP_ERR_INVALID_ARG, TAG,
                        "config or out_handle is NULL");

#if !CAN_DUAL_SUPPORTED
    ESP_LOGE(TAG, "Dual CAN is not supported on this target (SOC_TWAI_CONTROLLER_NUM=%d < 2)",
             (int)SOC_TWAI_CONTROLLER_NUM);
    return ESP_ERR_NOT_SUPPORTED;
#else
    ESP_RETURN_ON_ERROR(validate_dual_gpio_pins(config), TAG, "Dual CAN GPIO validation failed");

    esp_err_t ret = ESP_OK;
    struct can_dual_ctx_s *dual = calloc(1, sizeof(struct can_dual_ctx_s));
    ESP_RETURN_ON_FALSE(dual != NULL, ESP_ERR_NO_MEM, TAG, "Failed to allocate Dual CAN context");

    dual->rx_notify_sem = xSemaphoreCreateBinary();
    ESP_GOTO_ON_FALSE(dual->rx_notify_sem != NULL, ESP_ERR_NO_MEM, err, TAG,
                      "Failed to create Dual CAN RX notify semaphore");

    for (int i = 0; i < CAN_BUS_COUNT; i++) {
        ESP_GOTO_ON_ERROR(can_init_internal(&config->bus[i], dual->rx_notify_sem, true, &dual->bus[i]),
                          err, TAG, "Failed to initialize CAN_BUS_%d", i);
    }

    *out_handle = dual;
    return ESP_OK;

err:
    for (int i = CAN_BUS_COUNT - 1; i >= 0; i--) {
        if (dual->bus[i] != NULL) {
            (void)can_deinit_internal(dual->bus[i], true);
            dual->bus[i] = NULL;
        }
    }
    if (dual->rx_notify_sem != NULL) {
        vSemaphoreDelete(dual->rx_notify_sem);
    }
    free(dual);
    return ret;
#endif
}

esp_err_t can_dual_deinit(can_dual_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    esp_err_t first_err = ESP_OK;
    for (int i = CAN_BUS_COUNT - 1; i >= 0; i--) {
        if (handle->bus[i] != NULL) {
            esp_err_t err = can_deinit_internal(handle->bus[i], true);
            if (err != ESP_OK && first_err == ESP_OK) {
                first_err = err;
            }
            handle->bus[i] = NULL;
        }
    }

    if (handle->rx_notify_sem != NULL) {
        vSemaphoreDelete(handle->rx_notify_sem);
    }
    free(handle);
    return first_err;
}

can_handle_t can_dual_get_bus(can_dual_handle_t handle, can_bus_id_t bus_id)
{
    if (handle == NULL || !is_valid_dual_bus_id(bus_id)) {
        return NULL;
    }
    return handle->bus[(int)bus_id];
}

esp_err_t can_dual_send_frame(can_dual_handle_t handle, can_bus_id_t bus_id, const can_frame_t *frame)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_send_frame(bus, frame);
}

esp_err_t can_dual_send_data(can_dual_handle_t handle, can_bus_id_t bus_id,
                             uint16_t id, const uint8_t *data, uint8_t len)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_send_data(bus, id, data, len);
}

esp_err_t can_dual_send_multi(can_dual_handle_t handle, can_bus_id_t bus_id,
                              const can_frame_t *frames, size_t count)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_send_multi(bus, frames, count);
}

esp_err_t can_dual_send_struct_raw(can_dual_handle_t handle, can_bus_id_t bus_id,
                                   uint16_t id, const void *data, size_t len)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_send_struct_raw(bus, id, data, len);
}

esp_err_t can_dual_forward(can_dual_handle_t handle, can_bus_id_t to_bus, const can_frame_t *frame)
{
    can_handle_t bus = can_dual_get_bus(handle, to_bus);
    ESP_RETURN_ON_FALSE(bus != NULL && frame != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
    return can_send_frame(bus, frame);
}

esp_err_t can_dual_receive_wait(can_dual_handle_t handle, can_bus_id_t *out_bus,
                                can_frame_t *out_frame, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL && out_frame != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    if (can_dual_try_pop_any(handle, out_bus, out_frame)) {
        return ESP_OK;
    }
    if (timeout_ms == 0U) {
        return ESP_ERR_TIMEOUT;
    }

    if (timeout_ms == CAN_WAIT_FOREVER) {
        while (1) {
            (void)xSemaphoreTake(handle->rx_notify_sem, portMAX_DELAY);
            if (can_dual_try_pop_any(handle, out_bus, out_frame)) {
                return ESP_OK;
            }
        }
    }

    TickType_t ticks_to_wait = ms_to_ticks(timeout_ms);
    TimeOut_t timeout_state;
    vTaskSetTimeOutState(&timeout_state);

    while (1) {
        if (xTaskCheckForTimeOut(&timeout_state, &ticks_to_wait) != pdFALSE) {
            return can_dual_try_pop_any(handle, out_bus, out_frame) ? ESP_OK : ESP_ERR_TIMEOUT;
        }
        (void)xSemaphoreTake(handle->rx_notify_sem, ticks_to_wait);
        if (can_dual_try_pop_any(handle, out_bus, out_frame)) {
            return ESP_OK;
        }
    }
}

esp_err_t can_dual_receive_clear_queue(can_dual_handle_t handle, can_bus_id_t bus_id)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_receive_clear_queue(bus);
}

esp_err_t can_dual_reconfig_filter(can_dual_handle_t handle, can_bus_id_t bus_id,
                                   const can_filter_config_t *filter)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_reconfig_filter(bus, filter);
}

esp_err_t can_dual_recover(can_dual_handle_t handle, can_bus_id_t bus_id)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_recover(bus);
}

esp_err_t can_dual_get_status(can_dual_handle_t handle, can_bus_id_t bus_id,
                              can_status_t *out_status)
{
    can_handle_t bus = can_dual_get_bus(handle, bus_id);
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid Dual CAN handle or bus_id");
    return can_get_status(bus, out_status);
}
