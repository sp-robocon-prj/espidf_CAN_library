#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "CAN_send.h"
#include "CAN_receive.h"

/**
 * 0: 送信側（複数ID 0x101, 0x102, 0x200 へ異なるデータを待機なしで一括即配信）
 * 1: 受信側A（Dual ID フィルタ: 0x101 & 0x200 のみ受信）
 * 2: 受信側B（単一 ID フィルタ: 0x102 のみ受信）
 */
#ifndef APP_ROLE
#define APP_ROLE            0
#endif

#ifndef CAN_TX_GPIO
#if CONFIG_IDF_TARGET_ESP32C6
#define CAN_TX_GPIO         GPIO_NUM_21
#else
#define CAN_TX_GPIO         GPIO_NUM_5
#endif
#endif

#ifndef CAN_RX_GPIO
#if CONFIG_IDF_TARGET_ESP32C6
#define CAN_RX_GPIO         GPIO_NUM_20
#else
#define CAN_RX_GPIO         GPIO_NUM_4
#endif
#endif

#define CAN_BITRATE_BPS     500000

#define CAN_ID_MOTOR_A      0x101
#define CAN_ID_MOTOR_B      0x102
#define CAN_ID_SENSOR_CMD   0x200

static const char *TAG = "can_demo";

__attribute__((unused))
static void run_sender_demo(void)
{
    /* デフォルトで fail_retry_cnt = 0（シングルショット即配信） */
    can_send_config_t cfg = CAN_SEND_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);
    can_send_handle_t tx_handle = NULL;
    ESP_ERROR_CHECK(can_send_init(&cfg, &tx_handle));
    ESP_LOGI(TAG, "[SENDER] init OK (TX=%d, RX=%d, %d bps)", CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);

    uint8_t seq = 0;
    uint32_t tick_cnt = 0;
    while (1) {
        /* 複数の異なる標準IDへ、それぞれ別データを待機なしで一括即送信 */
        can_send_frame_t batch[] = {
            {
                .id = CAN_ID_MOTOR_A,
                .data = { seq, 0x10, 0x20, 0x30 },
                .len = 4,
            },
            {
                .id = CAN_ID_MOTOR_B,
                .data = { seq, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE },
                .len = 6,
            },
            {
                .id = CAN_ID_SENSOR_CMD,
                .data = { 0x01, seq },
                .len = 2,
            },
        };

        esp_err_t err = can_send_multi(tx_handle, batch, sizeof(batch) / sizeof(batch[0]));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "[SENDER] send_multi failed: %s", esp_err_to_name(err));
            if (err == ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG, "[SENDER] Bus-Off detected, starting recovery...");
                can_send_recover(tx_handle);
            }
        }

        if ((tick_cnt % 100) == 0) {
            can_send_status_t st = {0};
            if (can_send_get_status(tx_handle, &st) == ESP_OK) {
                ESP_LOGI(TAG, "[SENDER] seq=%u ok=%lu fail=%lu bus_err=%lu tec=%u rec=%u state=%d q_rem=%lu",
                         seq,
                         (unsigned long)st.tx_success_count,
                         (unsigned long)st.tx_fail_count,
                         (unsigned long)st.bus_err_count,
                         st.tx_error_count,
                         st.rx_error_count,
                         (int)st.state,
                         (unsigned long)st.tx_queue_remaining);
            }
        }

        seq++;
        tick_cnt++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

__attribute__((unused))
static void run_receiver_demo(bool dual_mode)
{
    /* デフォルトで overwrite_on_full = true（キュー満杯時は古いフレームを破棄して最新を保持） */
    can_receive_config_t cfg = CAN_RECEIVE_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);
    const char *role_label = dual_mode ? "RX_DUAL" : "RX_SINGLE";

    if (dual_mode) {
        /* Dual ID フィルタ: 0x101 と 0x200 の2つの標準IDのみ受信 */
        cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_DUAL_ID(
            CAN_ID_MOTOR_A,
            CAN_ID_SENSOR_CMD
        );
    } else {
        /* 単一 ID フィルタ: 0x102 のみ受信 */
        cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_SINGLE_ID(
            CAN_ID_MOTOR_B
        );
    }

    can_receive_handle_t rx_handle = NULL;
    ESP_ERROR_CHECK(can_receive_init(&cfg, &rx_handle));
    ESP_LOGI(TAG, "[%s] init OK (TX=%d, RX=%d, %d bps)", role_label, CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);

    can_receive_frame_t rx_frame = {0};
    uint32_t tick_cnt = 0;
    while (1) {
        /* 届いているフレームを待機なしでまとめて取得 */
        while (can_receive_read(rx_handle, &rx_frame) == ESP_OK) {
            ESP_LOGI(TAG, "[%s] RX ID=0x%03X len=%u data=[%02X %02X %02X %02X %02X %02X %02X %02X]",
                     role_label, rx_frame.id, rx_frame.len,
                     rx_frame.data[0], rx_frame.data[1], rx_frame.data[2], rx_frame.data[3],
                     rx_frame.data[4], rx_frame.data[5], rx_frame.data[6], rx_frame.data[7]);
        }

        if ((tick_cnt % 100) == 0) {
            can_receive_status_t st = {0};
            if (can_receive_get_status(rx_handle, &st) == ESP_OK) {
                ESP_LOGI(TAG, "[%s] stat rx=%lu drop=%lu bus_err=%lu tec=%u rec=%u state=%d",
                         role_label,
                         (unsigned long)st.rx_count,
                         (unsigned long)st.rx_drop_count,
                         (unsigned long)st.bus_err_count,
                         st.tx_error_count,
                         st.rx_error_count,
                         (int)st.state);
                if (st.state == TWAI_ERROR_BUS_OFF) {
                    ESP_LOGW(TAG, "[%s] Bus-Off detected, starting recovery...", role_label);
                    can_receive_recover(rx_handle);
                }
            }
        }

        tick_cnt++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void)
{
#if APP_ROLE == 0
    run_sender_demo();
#elif APP_ROLE == 1
    run_receiver_demo(true);
#else
    run_receiver_demo(false);
#endif
}
