#include "CAN_receive.h"

#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "soc/soc_caps.h"

static const char *TAG = "CAN_receive";

struct can_receive_ctx_s {
    twai_node_handle_t node;
    QueueHandle_t rx_queue;
    SemaphoreHandle_t ctrl_mutex;
    bool overwrite_on_full;
    atomic_uint_fast32_t rx_count;
    atomic_uint_fast32_t rx_drop_count;
};

static bool IRAM_ATTR can_receive_on_rx_done(twai_node_handle_t handle,
                                             const twai_rx_done_event_data_t *edata,
                                             void *user_ctx)
{
    (void)edata;
    struct can_receive_ctx_s *ctx = (struct can_receive_ctx_s *)user_ctx;
    BaseType_t higher_prio_woken = pdFALSE;

    uint8_t raw_buf[CAN_RECEIVE_MAX_DATA_LEN] = {0};
    twai_frame_t raw_frame = {
        .buffer = raw_buf,
        .buffer_len = sizeof(raw_buf),
    };

    if (twai_node_receive_from_isr(handle, &raw_frame) != ESP_OK) {
        return false;
    }

    /* 拡張IDは使用しないため、全受信モード等でも必ず除外する */
    if (raw_frame.header.ide) {
        return false;
    }

    uint16_t len = twaifd_dlc2len(raw_frame.header.dlc);
    if (len > CAN_RECEIVE_MAX_DATA_LEN) {
        len = CAN_RECEIVE_MAX_DATA_LEN;
    }

    can_receive_frame_t msg = {
        .id = (uint16_t)(raw_frame.header.id & CAN_RECEIVE_STD_ID_MAX),
        .len = (uint8_t)len,
        .rtr = (raw_frame.header.rtr != 0),
        .timestamp_us = raw_frame.header.timestamp,
    };
    if (!msg.rtr && len > 0) {
        memcpy(msg.data, raw_buf, len);
    }

    if (xQueueSendFromISR(ctx->rx_queue, &msg, &higher_prio_woken) == pdTRUE) {
        atomic_fetch_add_explicit(&ctx->rx_count, 1, memory_order_relaxed);
    } else if (ctx->overwrite_on_full) {
        /* リアルタイム優先: 最古フレームを破棄して最新フレームを格納 */
        can_receive_frame_t discarded;
        (void)xQueueReceiveFromISR(ctx->rx_queue, &discarded, &higher_prio_woken);
        if (xQueueSendFromISR(ctx->rx_queue, &msg, &higher_prio_woken) == pdTRUE) {
            atomic_fetch_add_explicit(&ctx->rx_count, 1, memory_order_relaxed);
        }
        atomic_fetch_add_explicit(&ctx->rx_drop_count, 1, memory_order_relaxed);
    } else {
        atomic_fetch_add_explicit(&ctx->rx_drop_count, 1, memory_order_relaxed);
    }

    return (higher_prio_woken == pdTRUE);
}

static bool IRAM_ATTR can_receive_on_error(twai_node_handle_t handle,
                                           const twai_error_event_data_t *edata,
                                           void *user_ctx)
{
    (void)handle;
    (void)edata;
    (void)user_ctx;
    return false;
}

static esp_err_t validate_filter(const can_receive_filter_config_t *filter)
{
    if (filter == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    switch (filter->mode) {
    case CAN_RECEIVE_FILTER_ACCEPT_ALL:
        return ESP_OK;

    case CAN_RECEIVE_FILTER_SINGLE:
        if (filter->id1 > CAN_RECEIVE_STD_ID_MAX || filter->mask1 > CAN_RECEIVE_STD_ID_MASK) {
            ESP_LOGE(TAG, "Invalid SINGLE filter id1=0x%X mask1=0x%X (std 11-bit max 0x%X)",
                     filter->id1, filter->mask1, CAN_RECEIVE_STD_ID_MAX);
            return ESP_ERR_INVALID_ARG;
        }
        return ESP_OK;

    case CAN_RECEIVE_FILTER_DUAL:
        if (filter->id1 > CAN_RECEIVE_STD_ID_MAX || filter->mask1 > CAN_RECEIVE_STD_ID_MASK ||
            filter->id2 > CAN_RECEIVE_STD_ID_MAX || filter->mask2 > CAN_RECEIVE_STD_ID_MASK) {
            ESP_LOGE(TAG, "Invalid DUAL filter id1=0x%X mask1=0x%X id2=0x%X mask2=0x%X (std 11-bit max 0x%X)",
                     filter->id1, filter->mask1, filter->id2, filter->mask2, CAN_RECEIVE_STD_ID_MAX);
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
static esp_err_t apply_filter_stopped(twai_node_handle_t node, const can_receive_filter_config_t *filter)
{
    twai_mask_filter_config_t filter0 = {0};

    switch (filter->mode) {
    case CAN_RECEIVE_FILTER_ACCEPT_ALL:
        filter0.id = 0;
        filter0.mask = 0;
        filter0.is_ext = false;
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 0, &filter0), TAG, "config ACCEPT_ALL filter failed");
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        {
            twai_mask_filter_config_t disable_cfg = {
                .id = UINT32_MAX,
                .mask = UINT32_MAX,
            };
            ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 1, &disable_cfg), TAG, "disable filter 1 failed");
        }
#endif
        return ESP_OK;

    case CAN_RECEIVE_FILTER_SINGLE:
        filter0.id = filter->id1;
        filter0.mask = filter->mask1;
        filter0.is_ext = false;
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 0, &filter0), TAG, "config SINGLE filter failed");
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        {
            twai_mask_filter_config_t disable_cfg = {
                .id = UINT32_MAX,
                .mask = UINT32_MAX,
            };
            ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 1, &disable_cfg), TAG, "disable filter 1 failed");
        }
#endif
        return ESP_OK;

    case CAN_RECEIVE_FILTER_DUAL:
#if SOC_TWAI_MASK_FILTER_NUM >= 2
        /* 複数ハードウェアフィルタを持つチップ（TWAI-FD等）では filter 0 / 1 を個別に設定 */
        filter0.id = filter->id1;
        filter0.mask = filter->mask1;
        filter0.is_ext = false;
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 0, &filter0), TAG, "config DUAL filter 0 failed");

        {
            twai_mask_filter_config_t filter1 = {
                .id = filter->id2,
                .mask = filter->mask2,
                .is_ext = false,
                .no_fd = true,
            };
            ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 1, &filter1), TAG, "config DUAL filter 1 failed");
        }
#else
        /* Classic TWAI（ESP32 / ESP32-C3 / S3 / C6 等）は 16bit Dual Filter モードを使用 */
        filter0 = twai_make_dual_filter(filter->id1, filter->mask1, filter->id2, filter->mask2, false);
        filter0.no_fd = true;
        ESP_RETURN_ON_ERROR(twai_node_config_mask_filter(node, 0, &filter0), TAG, "config DUAL filter failed");
#endif
        return ESP_OK;

    default:
        return ESP_ERR_INVALID_ARG;
    }
}

esp_err_t can_receive_init(const can_receive_config_t *config, can_receive_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config != NULL && out_handle != NULL, ESP_ERR_INVALID_ARG, TAG, "config or out_handle is NULL");
    ESP_RETURN_ON_FALSE(config->bitrate > 0, ESP_ERR_INVALID_ARG, TAG, "bitrate must be > 0");
    ESP_RETURN_ON_ERROR(validate_filter(&config->filter), TAG, "Invalid filter config");

    esp_err_t ret = ESP_OK;
    struct can_receive_ctx_s *ctx = calloc(1, sizeof(struct can_receive_ctx_s));
    ESP_RETURN_ON_FALSE(ctx != NULL, ESP_ERR_NO_MEM, TAG, "Failed to allocate context");

    ctx->overwrite_on_full = config->overwrite_on_full;

    uint32_t rx_depth = (config->rx_queue_depth > 0) ? config->rx_queue_depth : CAN_RECEIVE_DEFAULT_RX_QUEUE_DEPTH;
    ctx->rx_queue = xQueueCreate(rx_depth, sizeof(can_receive_frame_t));
    ESP_GOTO_ON_FALSE(ctx->rx_queue != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create RX queue");

    ctx->ctrl_mutex = xSemaphoreCreateMutex();
    ESP_GOTO_ON_FALSE(ctx->ctrl_mutex != NULL, ESP_ERR_NO_MEM, err, TAG, "Failed to create control mutex");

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
        .fail_retry_cnt = 0,
        /* Normal モードでは ESP-IDF ドライバ仕様上 tx_queue_depth >= 1 が必須 */
        .tx_queue_depth = config->listen_only ? 0U : 1U,
        .flags = {
            .enable_listen_only = config->listen_only ? 1 : 0,
            .no_receive_rtr = config->no_receive_rtr ? 1 : 0,
        },
    };

    ESP_GOTO_ON_ERROR(twai_new_node_onchip(&node_cfg, &ctx->node), err, TAG, "twai_new_node_onchip failed");
    ESP_GOTO_ON_ERROR(apply_filter_stopped(ctx->node, &config->filter), err, TAG, "apply_filter failed");

    twai_event_callbacks_t cbs = {
        .on_rx_done = can_receive_on_rx_done,
        .on_error = can_receive_on_error,
    };
    ESP_GOTO_ON_ERROR(twai_node_register_event_callbacks(ctx->node, &cbs, ctx), err, TAG, "register callbacks failed");
    ESP_GOTO_ON_ERROR(twai_node_enable(ctx->node), err, TAG, "twai_node_enable failed");

    *out_handle = ctx;
    return ESP_OK;

err:
    if (ctx->node != NULL) {
        twai_node_delete(ctx->node);
    }
    if (ctx->ctrl_mutex != NULL) {
        vSemaphoreDelete(ctx->ctrl_mutex);
    }
    if (ctx->rx_queue != NULL) {
        vQueueDelete(ctx->rx_queue);
    }
    free(ctx);
    return ret;
}

esp_err_t can_receive_deinit(can_receive_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    esp_err_t err = twai_node_disable(handle->node);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "twai_node_disable returned %s", esp_err_to_name(err));
    }
    ESP_RETURN_ON_ERROR(twai_node_delete(handle->node), TAG, "twai_node_delete failed");

    vSemaphoreDelete(handle->ctrl_mutex);
    vQueueDelete(handle->rx_queue);
    free(handle);
    return ESP_OK;
}

esp_err_t can_receive_read(can_receive_handle_t handle, can_receive_frame_t *out_frame)
{
    ESP_RETURN_ON_FALSE(handle != NULL && out_frame != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    /* タイムアウト 0 で即取り出し（待機なし） */
    if (xQueueReceive(handle->rx_queue, out_frame, 0) != pdTRUE) {
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t can_receive_reconfig_filter(can_receive_handle_t handle, const can_receive_filter_config_t *filter)
{
    ESP_RETURN_ON_FALSE(handle != NULL && filter != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
    ESP_RETURN_ON_ERROR(validate_filter(filter), TAG, "Invalid filter config");

    if (xSemaphoreTake(handle->ctrl_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    esp_err_t ret = twai_node_disable(handle->node);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        xSemaphoreGive(handle->ctrl_mutex);
        return ret;
    }

    ret = apply_filter_stopped(handle->node, filter);
    esp_err_t en_err = twai_node_enable(handle->node);
    xSemaphoreGive(handle->ctrl_mutex);

    if (ret != ESP_OK) {
        return ret;
    }
    return en_err;
}

esp_err_t can_receive_clear_queue(can_receive_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    xQueueReset(handle->rx_queue);
    return ESP_OK;
}

esp_err_t can_receive_recover(can_receive_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    return twai_node_recover(handle->node);
}

esp_err_t can_receive_get_status(can_receive_handle_t handle, can_receive_status_t *out_status)
{
    ESP_RETURN_ON_FALSE(handle != NULL && out_status != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    twai_node_status_t status = {};
    twai_node_record_t record = {};
    ESP_RETURN_ON_ERROR(twai_node_get_info(handle->node, &status, &record), TAG, "twai_node_get_info failed");

    out_status->state = status.state;
    out_status->tx_error_count = status.tx_error_count;
    out_status->rx_error_count = status.rx_error_count;
    out_status->bus_err_count = record.bus_err_num;
    out_status->rx_count = (uint32_t)atomic_load_explicit(&handle->rx_count, memory_order_relaxed);
    out_status->rx_drop_count = (uint32_t)atomic_load_explicit(&handle->rx_drop_count, memory_order_relaxed);
    out_status->rx_queue_waiting = (uint32_t)uxQueueMessagesWaiting(handle->rx_queue);
    return ESP_OK;
}
