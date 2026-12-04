#include "CAN_send.h"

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

static const char *TAG = "CAN_send";

/** ハードウェアTXスロット分の上乗せ（HWバッファ + キュー全体を賄う） */
#define CAN_SEND_EXTRA_POOL_SLOTS   (4U)

typedef struct {
    twai_frame_t twai_frame; /**< 必ず先頭メンバにする（on_tx_done でポインタ復元するため） */
    uint8_t data[CAN_SEND_MAX_DATA_LEN];
} can_send_slot_t;

struct can_send_ctx_s {
    twai_node_handle_t node;
    SemaphoreHandle_t tx_mutex;
    QueueHandle_t free_slot_queue;
    can_send_slot_t *slot_pool;
    uint32_t pool_size;
    uint32_t tx_queue_depth;
    atomic_uint_fast32_t tx_success_count;
    atomic_uint_fast32_t tx_fail_count;
};

static bool IRAM_ATTR can_send_on_tx_done(twai_node_handle_t handle,
                                          const twai_tx_done_event_data_t *edata,
                                          void *user_ctx)
{
    (void)handle;
    struct can_send_ctx_s *ctx = (struct can_send_ctx_s *)user_ctx;
    BaseType_t higher_prio_woken = pdFALSE;

    if (edata->is_tx_success) {
        atomic_fetch_add_explicit(&ctx->tx_success_count, 1, memory_order_relaxed);
    } else {
        atomic_fetch_add_explicit(&ctx->tx_fail_count, 1, memory_order_relaxed);
    }

    if (edata->done_tx_frame != NULL) {
        can_send_slot_t *slot = (can_send_slot_t *)edata->done_tx_frame;
        xQueueSendFromISR(ctx->free_slot_queue, &slot, &higher_prio_woken);
    }

    return (higher_prio_woken == pdTRUE);
}

static bool IRAM_ATTR can_send_on_error(twai_node_handle_t handle,
                                        const twai_error_event_data_t *edata,
                                        void *user_ctx)
{
    (void)handle;
    (void)edata;
    (void)user_ctx;
    return false;
}

static esp_err_t validate_frame(const can_send_frame_t *frame)
{
    if (frame == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (frame->id > CAN_SEND_STD_ID_MAX) {
        ESP_LOGE(TAG, "Invalid standard ID: 0x%X (max 0x%X, extended ID not supported)",
                 frame->id, CAN_SEND_STD_ID_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    if (frame->len > CAN_SEND_MAX_DATA_LEN) {
        ESP_LOGE(TAG, "Invalid data length: %u (max %u)", frame->len, CAN_SEND_MAX_DATA_LEN);
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

static TickType_t ms_to_ticks(int timeout_ms)
{
    if (timeout_ms < 0) {
        return portMAX_DELAY;
    }
    if (timeout_ms == 0) {
        return 0;
    }
    return pdMS_TO_TICKS((uint32_t)timeout_ms);
}

static int ticks_to_ms(TickType_t ticks, bool infinite)
{
    if (infinite) {
        return -1;
    }
    if (ticks == 0) {
        return 0;
    }
    uint32_t ms = pdTICKS_TO_MS(ticks);
    return (ms == 0) ? 1 : (int)ms;
}

/**
 * Bus-Off 発生時にハードウェア内送信中だったスロットが on_tx_done 経由で返却されない場合がある。
 * TXミューテックス保持中かつドライバが完全にアイドルであれば全スロットを安全に再構築する。
 */
static void reclaim_slots_if_driver_idle(struct can_send_ctx_s *ctx)
{
    if (uxQueueMessagesWaiting(ctx->free_slot_queue) == ctx->pool_size) {
        return;
    }
    if (twai_node_transmit_wait_all_done(ctx->node, 0) == ESP_OK) {
        xQueueReset(ctx->free_slot_queue);
        for (uint32_t i = 0; i < ctx->pool_size; i++) {
            can_send_slot_t *slot = &ctx->slot_pool[i];
            xQueueSend(ctx->free_slot_queue, &slot, 0);
        }
    }
}

static esp_err_t enqueue_single_frame_locked(struct can_send_ctx_s *ctx,
                                             const can_send_frame_t *frame,
                                             bool infinite,
                                             TimeOut_t *timeout_state,
                                             TickType_t *ticks_remaining)
{
    if (uxQueueMessagesWaiting(ctx->free_slot_queue) == 0) {
        reclaim_slots_if_driver_idle(ctx);
    }

    TickType_t wait_ticks = infinite ? portMAX_DELAY : *ticks_remaining;
    can_send_slot_t *slot = NULL;
    if (xQueueReceive(ctx->free_slot_queue, &slot, wait_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (!infinite) {
        if (xTaskCheckForTimeOut(timeout_state, ticks_remaining) == pdTRUE) {
            *ticks_remaining = 0;
        }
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

    int tx_timeout_ms = ticks_to_ms(*ticks_remaining, infinite);
    esp_err_t err = twai_node_transmit(ctx->node, &slot->twai_frame, tx_timeout_ms);
    if (err != ESP_OK) {
        /* ドライバへ投入失敗したため即座にスロットを返却 */
        xQueueSend(ctx->free_slot_queue, &slot, 0);
        return err;
    }

    if (!infinite) {
        if (xTaskCheckForTimeOut(timeout_state, ticks_remaining) == pdTRUE) {
            *ticks_remaining = 0;
        }
    }

    return ESP_OK;
}

esp_err_t can_send_init(const can_send_config_t *config, can_send_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config != NULL && out_handle != NULL, ESP_ERR_INVALID_ARG, TAG, "config or out_handle is NULL");
    ESP_RETURN_ON_FALSE(config->bitrate > 0, ESP_ERR_INVALID_ARG, TAG, "bitrate must be > 0");
    ESP_RETURN_ON_FALSE(config->fail_retry_cnt >= -1 && config->fail_retry_cnt <= 15,
                        ESP_ERR_INVALID_ARG, TAG, "fail_retry_cnt out of range [-1, 15]");

    esp_err_t ret = ESP_OK;
    struct can_send_ctx_s *ctx = calloc(1, sizeof(struct can_send_ctx_s));
    ESP_RETURN_ON_FALSE(ctx != NULL, ESP_ERR_NO_MEM, TAG, "Failed to allocate context");

    uint32_t tx_depth = (config->tx_queue_depth > 0) ? config->tx_queue_depth : CAN_SEND_DEFAULT_TX_QUEUE_DEPTH;
    ctx->tx_queue_depth = tx_depth;
    ctx->pool_size = tx_depth + CAN_SEND_EXTRA_POOL_SLOTS;

    ctx->slot_pool = calloc(ctx->pool_size, sizeof(can_send_slot_t));
    ESP_GOTO_ON_FALSE(ctx->slot_pool != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to allocate TX slot pool");

    ctx->tx_mutex = xSemaphoreCreateMutex();
    ESP_GOTO_ON_FALSE(ctx->tx_mutex != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create TX mutex");

    ctx->free_slot_queue = xQueueCreate(ctx->pool_size, sizeof(can_send_slot_t *));
    ESP_GOTO_ON_FALSE(ctx->free_slot_queue != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create slot queue");

    for (uint32_t i = 0; i < ctx->pool_size; i++) {
        can_send_slot_t *slot = &ctx->slot_pool[i];
        xQueueSend(ctx->free_slot_queue, &slot, 0);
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
        .fail_retry_cnt = config->fail_retry_cnt,
        .tx_queue_depth = tx_depth,
        .flags = {
            .enable_self_test = config->enable_self_test ? 1 : 0,
            .enable_loopback = config->enable_loopback ? 1 : 0,
        },
    };

    ESP_GOTO_ON_ERROR(twai_new_node_onchip(&node_cfg, &ctx->node), err, TAG, "twai_new_node_onchip failed");

    twai_event_callbacks_t cbs = {
        .on_tx_done = can_send_on_tx_done,
        .on_error = can_send_on_error,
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
    if (ctx->tx_mutex != NULL) {
        vSemaphoreDelete(ctx->tx_mutex);
    }
    free(ctx->slot_pool);
    free(ctx);
    return ret;
}

esp_err_t can_send_deinit(can_send_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    esp_err_t err = twai_node_disable(handle->node);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "twai_node_disable returned %s", esp_err_to_name(err));
    }
    ESP_RETURN_ON_ERROR(twai_node_delete(handle->node), TAG, "twai_node_delete failed");

    vQueueDelete(handle->free_slot_queue);
    vSemaphoreDelete(handle->tx_mutex);
    free(handle->slot_pool);
    free(handle);
    return ESP_OK;
}

esp_err_t can_send_frame(can_send_handle_t handle, const can_send_frame_t *frame, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL && frame != NULL, ESP_ERR_INVALID_ARG, TAG, "handle or frame is NULL");
    return can_send_multi(handle, frame, 1, timeout_ms);
}

esp_err_t can_send_data(can_send_handle_t handle, uint16_t id, const uint8_t *data, uint8_t len, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(len <= CAN_SEND_MAX_DATA_LEN, ESP_ERR_INVALID_ARG, TAG, "len > 8");
    ESP_RETURN_ON_FALSE(len == 0 || data != NULL, ESP_ERR_INVALID_ARG, TAG, "data is NULL while len > 0");

    can_send_frame_t frame = {
        .id = id,
        .len = len,
        .priority = 0,
        .rtr = false,
    };
    if (len > 0) {
        memcpy(frame.data, data, len);
    }
    return can_send_multi(handle, &frame, 1, timeout_ms);
}

esp_err_t can_send_multi(can_send_handle_t handle, const can_send_frame_t *frames, size_t count, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL && frames != NULL && count > 0,
                        ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    /* 1フレームも投入する前に全フレームの妥当性をチェック */
    for (size_t i = 0; i < count; i++) {
        ESP_RETURN_ON_ERROR(validate_frame(&frames[i]), TAG, "Frame[%u] validation failed", (unsigned)i);
    }

    const bool infinite = (timeout_ms < 0);
    TimeOut_t timeout_state;
    TickType_t ticks_remaining = ms_to_ticks(timeout_ms);
    if (!infinite) {
        vTaskSetTimeOutState(&timeout_state);
    }

    if (xSemaphoreTake(handle->tx_mutex, infinite ? portMAX_DELAY : ticks_remaining) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (!infinite && xTaskCheckForTimeOut(&timeout_state, &ticks_remaining) == pdTRUE) {
        ticks_remaining = 0;
    }

    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < count; i++) {
        ret = enqueue_single_frame_locked(handle, &frames[i], infinite, &timeout_state, &ticks_remaining);
        if (ret != ESP_OK) {
            break;
        }
    }

    xSemaphoreGive(handle->tx_mutex);
    return ret;
}

esp_err_t can_send_wait_all_done(can_send_handle_t handle, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    esp_err_t err = twai_node_transmit_wait_all_done(handle->node, timeout_ms);
    if (err == ESP_OK) {
        if (xSemaphoreTake(handle->tx_mutex, 0) == pdTRUE) {
            reclaim_slots_if_driver_idle(handle);
            xSemaphoreGive(handle->tx_mutex);
        }
    }
    return err;
}

esp_err_t can_send_recover(can_send_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    return twai_node_recover(handle->node);
}

esp_err_t can_send_get_status(can_send_handle_t handle, can_send_status_t *out_status)
{
    ESP_RETURN_ON_FALSE(handle != NULL && out_status != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    twai_node_status_t status = {};
    twai_node_record_t record = {};
    ESP_RETURN_ON_ERROR(twai_node_get_info(handle->node, &status, &record), TAG, "twai_node_get_info failed");

    out_status->state = status.state;
    out_status->tx_error_count = status.tx_error_count;
    out_status->rx_error_count = status.rx_error_count;
    out_status->tx_queue_remaining = status.tx_queue_remaining;
    out_status->bus_err_count = record.bus_err_num;
    out_status->tx_success_count = (uint32_t)atomic_load_explicit(&handle->tx_success_count, memory_order_relaxed);
    out_status->tx_fail_count = (uint32_t)atomic_load_explicit(&handle->tx_fail_count, memory_order_relaxed);
    return ESP_OK;
}
