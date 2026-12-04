#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "CAN_send.h"
#include "CAN_receive.h"

/**
 * 1: 送信側デモ（複数IDへ異なるデータを一括送信）
 * 0: 受信側デモ（Dual ID フィルタで2つの標準IDを受信）
 */
#define APP_ROLE_SENDER     1

#define CAN_TX_GPIO         GPIO_NUM_4
#define CAN_RX_GPIO         GPIO_NUM_5
#define CAN_BITRATE_BPS     500000

#define CAN_ID_MOTOR_A      0x101
#define CAN_ID_MOTOR_B      0x102
#define CAN_ID_SENSOR_CMD   0x200

static const char *TAG = "can_demo";

__attribute__((unused))
static void run_sender_demo(void)
{
    can_send_config_t cfg = CAN_SEND_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);
    can_send_handle_t tx_handle = NULL;
    ESP_ERROR_CHECK(can_send_init(&cfg, &tx_handle));
    ESP_LOGI(TAG, "CAN_send initialized (TX=%d, RX=%d, %d bps)", CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);

    uint8_t seq = 0;
    while (1) {
        /* 複数の異なる標準IDへ、それぞれ別データをまとめて一括送信 */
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

        esp_err_t err = can_send_multi(tx_handle, batch, sizeof(batch) / sizeof(batch[0]), 100);
        if (err == ESP_OK) {
            err = can_send_wait_all_done(tx_handle, 100);
        }

        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Sent 3 frames (seq=%u)", seq);
        } else {
            ESP_LOGW(TAG, "Send failed: %s", esp_err_to_name(err));
            can_send_status_t st = {0};
            if (can_send_get_status(tx_handle, &st) == ESP_OK && st.state == TWAI_ERROR_BUS_OFF) {
                ESP_LOGW(TAG, "Bus-Off detected, starting recovery...");
                can_send_recover(tx_handle);
            }
        }

        seq++;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

__attribute__((unused))
static void run_receiver_demo(void)
{
    can_receive_config_t cfg = CAN_RECEIVE_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);
    /* Dual ID フィルタ例: 0x101 と 0x200 の2つの標準IDのみ受信 */
    cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_DUAL_ID(
        CAN_ID_MOTOR_A,
        CAN_ID_SENSOR_CMD
    );

    can_receive_handle_t rx_handle = NULL;
    ESP_ERROR_CHECK(can_receive_init(&cfg, &rx_handle));
    ESP_LOGI(TAG, "CAN_receive initialized (Dual ID: 0x%03X & 0x%03X)", CAN_ID_MOTOR_A, CAN_ID_SENSOR_CMD);

    can_receive_frame_t rx_frame = {0};
    while (1) {
        esp_err_t err = can_receive_read(rx_handle, &rx_frame, 1000);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "RX ID=0x%03X len=%u data=[%02X %02X %02X %02X %02X %02X %02X %02X]",
                     rx_frame.id, rx_frame.len,
                     rx_frame.data[0], rx_frame.data[1], rx_frame.data[2], rx_frame.data[3],
                     rx_frame.data[4], rx_frame.data[5], rx_frame.data[6], rx_frame.data[7]);
        } else if (err == ESP_ERR_TIMEOUT) {
            can_receive_status_t st = {0};
            if (can_receive_get_status(rx_handle, &st) == ESP_OK && st.state == TWAI_ERROR_BUS_OFF) {
                ESP_LOGW(TAG, "Bus-Off detected, starting recovery...");
                can_receive_recover(rx_handle);
            }
        }
    }
}

void app_main(void)
{
#if APP_ROLE_SENDER
    run_sender_demo();
#else
    run_receiver_demo();
#endif
}
