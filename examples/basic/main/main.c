#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "CAN.h"

/**
 * 0: 送受信両用デモ（複数ID 0x101, 0x102, 0x200 を10ms周期で送信しつつ、別タスクで Dual ID 0x301 & 0x302 をイベント駆動受信）
 * 1: 受信側デモ（別タスクで Dual ID フィルタ: 0x101 & 0x200 をイベント駆動受信）
 * 2: 送信専用デモ（受信無効フィルタで 0x101, 0x102, 0x200 を10ms周期で一括即送信）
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
#define CAN_ID_FEEDBACK_A   0x301
#define CAN_ID_FEEDBACK_B   0x302

static const char *TAG = "can_demo";

#if APP_ROLE == 0 || APP_ROLE == 1
static portMUX_TYPE s_rx_mux = portMUX_INITIALIZER_UNLOCKED;
static can_frame_t s_last_rx = {0};
static bool s_has_rx = false;

static void can_rx_task(void *arg)
{
    can_handle_t can = (can_handle_t)arg;
    can_frame_t rx_frame = {0};

    while (1) {
        /* フレーム到着までスリープ待機し、到着直後に即起床して処理する */
        if (can_receive_wait(can, &rx_frame, CAN_WAIT_FOREVER) == ESP_OK) {
            taskENTER_CRITICAL(&s_rx_mux);
            s_last_rx = rx_frame;
            s_has_rx = true;
            taskEXIT_CRITICAL(&s_rx_mux);
        }
    }
}
#endif

void app_main(void)
{
    can_config_t cfg = CAN_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);

#if APP_ROLE == 0
    /* 送受信両用: 複数台同時送信時のアービトレーション再送を有効化 */
    cfg.fail_retry_cnt = -1;
    cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_DUAL_ID(CAN_ID_FEEDBACK_A, CAN_ID_FEEDBACK_B);
    const char *role_name = "FULL_DUPLEX";
#elif APP_ROLE == 1
    /* 受信専用（Dual ID フィルタ） */
    cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_DUAL_ID(CAN_ID_MOTOR_A, CAN_ID_SENSOR_CMD);
    const char *role_name = "RX_DUAL";
#else
    /* 送信専用（RX 割り込みを止めて送信のみ） */
    cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_NONE();
    const char *role_name = "TX_ONLY";
#endif

    can_handle_t can = NULL;
    ESP_ERROR_CHECK(can_init(&cfg, &can));
    ESP_LOGI(TAG, "[%s] init OK (TX=%d, RX=%d, %d bps)", role_name, CAN_TX_GPIO, CAN_RX_GPIO, CAN_BITRATE_BPS);

#if APP_ROLE == 0 || APP_ROLE == 1
    BaseType_t rx_task_ok = xTaskCreate(can_rx_task, "can_rx_task", 3072, (void *)can, 5, NULL);
    ESP_ERROR_CHECK(rx_task_ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
#endif

    uint8_t seq = 0;
    uint32_t tick_cnt = 0;

    while (1) {
#if APP_ROLE == 0 || APP_ROLE == 2
        /* 複数の異なる標準IDへ、それぞれ別データを待機なしで一括即送信 */
        can_frame_t batch[] = {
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

        esp_err_t tx_err = can_send_multi(can, batch, sizeof(batch) / sizeof(batch[0]));
        if (tx_err == ESP_ERR_INVALID_STATE) {
            can_recover(can);
        }
#endif

        /* UART 詰まりによる Watchdog を防ぐためログは 500ms ごとに間引いて出力 */
        if ((tick_cnt % 50) == 0) {
            can_status_t st = {0};
            if (can_get_status(can, &st) == ESP_OK) {
                can_frame_t last_rx = {0};
                bool has_rx = false;
#if APP_ROLE == 0 || APP_ROLE == 1
                taskENTER_CRITICAL(&s_rx_mux);
                last_rx = s_last_rx;
                has_rx = s_has_rx;
                taskEXIT_CRITICAL(&s_rx_mux);
#endif
                if (has_rx) {
                    ESP_LOGI(TAG, "[%s] tx_ok=%lu rx=%lu drop=%lu err=%lu st=%d | last RX ID=0x%03X len=%u [%02X %02X %02X %02X]",
                             role_name,
                             (unsigned long)st.tx_success_count,
                             (unsigned long)st.rx_count,
                             (unsigned long)st.rx_drop_count,
                             (unsigned long)st.bus_err_count,
                             (int)st.state,
                             last_rx.id, last_rx.len,
                             last_rx.data[0], last_rx.data[1], last_rx.data[2], last_rx.data[3]);
                } else {
                    ESP_LOGI(TAG, "[%s] tx_ok=%lu tx_fail=%lu rx=%lu drop=%lu err=%lu st=%d",
                             role_name,
                             (unsigned long)st.tx_success_count,
                             (unsigned long)st.tx_fail_count,
                             (unsigned long)st.rx_count,
                             (unsigned long)st.rx_drop_count,
                             (unsigned long)st.bus_err_count,
                             (int)st.state);
                }
                if (st.state == TWAI_ERROR_BUS_OFF) {
                    can_recover(can);
                }
            }
        }

        seq++;
        tick_cnt++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
