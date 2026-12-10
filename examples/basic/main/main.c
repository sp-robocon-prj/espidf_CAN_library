#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "CAN.h"
#include "can_messages.h"

/**
 * 0: 送受信両用デモ（複数ID 0x101, 0x102, 0x200 を10ms周期で struct 一括送信しつつ、別タスクで Dual ID 0x301 & 0x302 をイベント駆動受信）
 * 1: 受信側デモ（別タスクで Dual ID フィルタ: 0x101 & 0x200 をイベント駆動受信して各 struct へ展開）
 * 2: 送信専用デモ（受信無効フィルタで 0x101, 0x102, 0x200 を10ms周期で struct 一括即送信）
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

static const char *TAG = "can_demo";

#if APP_ROLE == 0 || APP_ROLE == 1
typedef struct {
    bool has_rx;
    uint16_t last_id;
#if APP_ROLE == 0
    feedback_data_t feedback_a;
    feedback_data_t feedback_b;
#else
    motor_a_cmd_t motor_a;
    sensor_cmd_t sensor_cmd;
#endif
} rx_store_t;

static portMUX_TYPE s_rx_mux = portMUX_INITIALIZER_UNLOCKED;
static rx_store_t s_rx_store = {0};

static void can_rx_task(void *arg)
{
    can_handle_t can = (can_handle_t)arg;
    can_frame_t rx_frame = {0};

    while (1) {
        /* フレーム到着までスリープ待機し、到着直後に即起床して対応する struct へ展開する */
        if (can_receive_wait(can, &rx_frame, CAN_WAIT_FOREVER) == ESP_OK) {
#if APP_ROLE == 0
            if (rx_frame.id == CAN_ID_FEEDBACK_A || rx_frame.id == CAN_ID_FEEDBACK_B) {
                feedback_data_t fb = {0};
                if (can_frame_unpack(&rx_frame, &fb) == ESP_OK) {
                    taskENTER_CRITICAL(&s_rx_mux);
                    if (rx_frame.id == CAN_ID_FEEDBACK_A) {
                        s_rx_store.feedback_a = fb;
                    } else {
                        s_rx_store.feedback_b = fb;
                    }
                    s_rx_store.last_id = rx_frame.id;
                    s_rx_store.has_rx = true;
                    taskEXIT_CRITICAL(&s_rx_mux);
                }
            }
#else
            switch (rx_frame.id) {
            case CAN_ID_MOTOR_A: {
                motor_a_cmd_t cmd = {0};
                if (can_frame_unpack(&rx_frame, &cmd) == ESP_OK) {
                    taskENTER_CRITICAL(&s_rx_mux);
                    s_rx_store.motor_a = cmd;
                    s_rx_store.last_id = rx_frame.id;
                    s_rx_store.has_rx = true;
                    taskEXIT_CRITICAL(&s_rx_mux);
                }
                break;
            }
            case CAN_ID_SENSOR_CMD: {
                sensor_cmd_t cmd = {0};
                if (can_frame_unpack(&rx_frame, &cmd) == ESP_OK) {
                    taskENTER_CRITICAL(&s_rx_mux);
                    s_rx_store.sensor_cmd = cmd;
                    s_rx_store.last_id = rx_frame.id;
                    s_rx_store.has_rx = true;
                    taskEXIT_CRITICAL(&s_rx_mux);
                }
                break;
            }
            default:
                break;
            }
#endif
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

#if APP_ROLE == 0 || APP_ROLE == 2
    uint8_t seq = 0;
#endif
    uint32_t tick_cnt = 0;

    while (1) {
#if APP_ROLE == 0 || APP_ROLE == 2
        /* 各IDのデータを struct で組み立てて、そのまま待機なしで一括即送信 */
        motor_a_cmd_t motor_a = {
            .seq = seq,
            .target_rpm = 1500,
            .mode = 1,
        };
        motor_b_cmd_t motor_b = {
            .seq = seq,
            .target_rpm = -800,
            .torque_limit = 500,
            .flags = 0x03,
        };
        sensor_cmd_t sensor_cmd = {
            .command = 0x01,
            .seq = seq,
        };

        can_frame_t batch[] = {
            can_frame_from_struct(CAN_ID_MOTOR_A, &motor_a),
            can_frame_from_struct(CAN_ID_MOTOR_B, &motor_b),
            can_frame_from_struct(CAN_ID_SENSOR_CMD, &sensor_cmd),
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
#if APP_ROLE == 0 || APP_ROLE == 1
                rx_store_t snap = {0};
                taskENTER_CRITICAL(&s_rx_mux);
                snap = s_rx_store;
                taskEXIT_CRITICAL(&s_rx_mux);

                if (snap.has_rx) {
#if APP_ROLE == 0
                    const feedback_data_t *fb = (snap.last_id == CAN_ID_FEEDBACK_A)
                                                    ? &snap.feedback_a
                                                    : &snap.feedback_b;
                    ESP_LOGI(TAG, "[%s] tx_ok=%lu rx=%lu drop=%lu err=%lu st=%d | last RX ID=0x%03X seq=%u rpm=%d status=0x%02X",
                             role_name,
                             (unsigned long)st.tx_success_count,
                             (unsigned long)st.rx_count,
                             (unsigned long)st.rx_drop_count,
                             (unsigned long)st.bus_err_count,
                             (int)st.state,
                             snap.last_id,
                             fb->seq, fb->actual_rpm, fb->status);
#else
                    ESP_LOGI(TAG, "[%s] rx=%lu drop=%lu err=%lu st=%d | motorA(seq=%u rpm=%d mode=%u) sensor(cmd=0x%02X seq=%u)",
                             role_name,
                             (unsigned long)st.rx_count,
                             (unsigned long)st.rx_drop_count,
                             (unsigned long)st.bus_err_count,
                             (int)st.state,
                             snap.motor_a.seq, snap.motor_a.target_rpm, snap.motor_a.mode,
                             snap.sensor_cmd.command, snap.sensor_cmd.seq);
#endif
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
#else
                ESP_LOGI(TAG, "[%s] tx_ok=%lu tx_fail=%lu rx=%lu drop=%lu err=%lu st=%d",
                         role_name,
                         (unsigned long)st.tx_success_count,
                         (unsigned long)st.tx_fail_count,
                         (unsigned long)st.rx_count,
                         (unsigned long)st.rx_drop_count,
                         (unsigned long)st.bus_err_count,
                         (int)st.state);
#endif
                if (st.state == TWAI_ERROR_BUS_OFF) {
                    can_recover(can);
                }
            }
        }

#if APP_ROLE == 0 || APP_ROLE == 2
        seq++;
#endif
        tick_cnt++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
