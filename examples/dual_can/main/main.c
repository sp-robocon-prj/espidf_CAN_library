#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "CAN.h"
#include "can_messages.h"

/**
 * 0: 独立 2 系統デモ
 *    - CAN_BUS_0 (1 Mbps): モータ系統へ定期送信しつつフィードバック受信
 *    - CAN_BUS_1 (500 kbps): センサ系統へ定期送信しつつセンサ値受信
 *    - 1 つの受信タスクで can_dual_receive_wait() により両バスを同時イベント駆動受信
 *
 * 1: 単体 Dual CAN 疎通確認デモ（ESP32-C6 等 1 枚 + トランシーバー 2 個を直結して確認）
 *    - CAN_BUS_0 と CAN_BUS_1 を同一ボーレート (500 kbps) で初期化し、
 *      トランシーバーの CANH-CANH / CANL-CANL 同士を接続（終端抵抗あり）
 *    - CAN_BUS_0 -> CAN_BUS_1 および CAN_BUS_1 -> CAN_BUS_0 の双方向送受信を 1 枚で確認可能
 */
#ifndef APP_MODE
#define APP_MODE                0
#endif

/* デフォルト GPIO 割り当て（ストラッピングピン・USB-JTAG を避けた構成） */
#ifndef CAN0_TX_GPIO
#if CONFIG_IDF_TARGET_ESP32C6
#define CAN0_TX_GPIO            GPIO_NUM_21
#else
#define CAN0_TX_GPIO            GPIO_NUM_5
#endif
#endif

#ifndef CAN0_RX_GPIO
#if CONFIG_IDF_TARGET_ESP32C6
#define CAN0_RX_GPIO            GPIO_NUM_20
#else
#define CAN0_RX_GPIO            GPIO_NUM_4
#endif
#endif

#ifndef CAN1_TX_GPIO
#if CONFIG_IDF_TARGET_ESP32C6
#define CAN1_TX_GPIO            GPIO_NUM_5
#else
#define CAN1_TX_GPIO            GPIO_NUM_7
#endif
#endif

#ifndef CAN1_RX_GPIO
#if CONFIG_IDF_TARGET_ESP32C6
#define CAN1_RX_GPIO            GPIO_NUM_4
#else
#define CAN1_RX_GPIO            GPIO_NUM_6
#endif
#endif

#if APP_MODE == 1
#define CAN0_BITRATE_BPS        500000U
#define CAN1_BITRATE_BPS        500000U
#else
#define CAN0_BITRATE_BPS        1000000U
#define CAN1_BITRATE_BPS        500000U
#endif

static const char *TAG = "dual_can_demo";

#if CAN_DUAL_SUPPORTED
typedef struct {
    bool has_rx[CAN_BUS_COUNT];
    uint16_t last_id[CAN_BUS_COUNT];
    uint8_t last_seq[CAN_BUS_COUNT];
    uint32_t rx_frames[CAN_BUS_COUNT];
} dual_rx_summary_t;

static portMUX_TYPE s_rx_mux = portMUX_INITIALIZER_UNLOCKED;
static dual_rx_summary_t s_rx_summary = {0};

static void dual_can_rx_task(void *arg)
{
    can_dual_handle_t dual = (can_dual_handle_t)arg;
    can_bus_id_t bus = CAN_BUS_0;
    can_frame_t frame = {0};

    while (1) {
        /* 1 つのタスクで CAN_BUS_0 / CAN_BUS_1 の両方からイベント駆動受信 */
        if (can_dual_receive_wait(dual, &bus, &frame, CAN_WAIT_FOREVER) == ESP_OK) {
            uint8_t seq = 0;

            if (bus == CAN_BUS_0) {
                if (frame.id == CAN0_ID_MOTOR_FB) {
                    motor_fb_t fb = {0};
                    if (can_frame_unpack(&frame, &fb) == ESP_OK) {
                        seq = fb.seq;
                    }
                } else if (frame.id == CAN1_ID_SENSOR_CMD) {
                    sensor_cmd_t cmd = {0};
                    if (can_frame_unpack(&frame, &cmd) == ESP_OK) {
                        seq = cmd.seq;
                    }
                }
            } else if (bus == CAN_BUS_1) {
                if (frame.id == CAN1_ID_SENSOR_DATA) {
                    sensor_data_t data = {0};
                    if (can_frame_unpack(&frame, &data) == ESP_OK) {
                        seq = data.seq;
                    }
                } else if (frame.id == CAN0_ID_MOTOR_CMD) {
                    motor_cmd_t cmd = {0};
                    if (can_frame_unpack(&frame, &cmd) == ESP_OK) {
                        seq = cmd.seq;
                    }
                }
            }

            taskENTER_CRITICAL(&s_rx_mux);
            s_rx_summary.has_rx[bus] = true;
            s_rx_summary.last_id[bus] = frame.id;
            s_rx_summary.last_seq[bus] = seq;
            s_rx_summary.rx_frames[bus]++;
            taskEXIT_CRITICAL(&s_rx_mux);
        }
    }
}
#endif

void app_main(void)
{
#if !CAN_DUAL_SUPPORTED
    ESP_LOGE(TAG, "This target has only %u TWAI controller(s); Dual CAN requires >= 2.",
             (unsigned)CAN_MAX_CONTROLLERS);
    return;
#else
    can_dual_config_t cfg = CAN_DUAL_CONFIG_DEFAULT(
        CAN0_TX_GPIO, CAN0_RX_GPIO, CAN0_BITRATE_BPS,
        CAN1_TX_GPIO, CAN1_RX_GPIO, CAN1_BITRATE_BPS
    );

#if APP_MODE == 1
    /* 1 枚直結テスト: 相手バスが送る ID をそれぞれ受信フィルタに設定 */
    cfg.bus[CAN_BUS_0].filter = (can_filter_config_t)CAN_FILTER_CONFIG_SINGLE_ID(CAN1_ID_SENSOR_CMD);
    cfg.bus[CAN_BUS_1].filter = (can_filter_config_t)CAN_FILTER_CONFIG_SINGLE_ID(CAN0_ID_MOTOR_CMD);
    const char *mode_name = "DUAL_CROSS_TEST";
#else
    /* 独立 2 系統: 各バスに別々のフィルタを設定 */
    cfg.bus[CAN_BUS_0].filter = (can_filter_config_t)CAN_FILTER_CONFIG_SINGLE_ID(CAN0_ID_MOTOR_FB);
    cfg.bus[CAN_BUS_1].filter = (can_filter_config_t)CAN_FILTER_CONFIG_SINGLE_ID(CAN1_ID_SENSOR_DATA);
    const char *mode_name = "DUAL_INDEPENDENT";
#endif

    can_dual_handle_t dual = NULL;
    ESP_ERROR_CHECK(can_dual_init(&cfg, &dual));
    ESP_LOGI(TAG, "[%s] Dual CAN init OK (max controllers=%u)", mode_name, (unsigned)CAN_MAX_CONTROLLERS);
    ESP_LOGI(TAG, "  CAN_BUS_0: TX=%d RX=%d bitrate=%lu bps",
             CAN0_TX_GPIO, CAN0_RX_GPIO, (unsigned long)CAN0_BITRATE_BPS);
    ESP_LOGI(TAG, "  CAN_BUS_1: TX=%d RX=%d bitrate=%lu bps",
             CAN1_TX_GPIO, CAN1_RX_GPIO, (unsigned long)CAN1_BITRATE_BPS);

    BaseType_t rx_task_ok = xTaskCreate(dual_can_rx_task, "dual_can_rx", 3072, (void *)dual, 5, NULL);
    ESP_ERROR_CHECK(rx_task_ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    uint8_t seq = 0;
    uint32_t tick_cnt = 0;

    while (1) {
        motor_cmd_t motor_cmd = {
            .seq = seq,
            .target_rpm = 1200,
            .mode = 1,
        };
        sensor_cmd_t sensor_cmd = {
            .seq = seq,
            .command = 0x01,
        };

        /* CAN_BUS_0 と CAN_BUS_1 へそれぞれ非ブロッキング即送信 */
        if (can_dual_send_struct(dual, CAN_BUS_0, CAN0_ID_MOTOR_CMD, &motor_cmd) == ESP_ERR_INVALID_STATE) {
            can_dual_recover(dual, CAN_BUS_0);
        }
        if (can_dual_send_struct(dual, CAN_BUS_1, CAN1_ID_SENSOR_CMD, &sensor_cmd) == ESP_ERR_INVALID_STATE) {
            can_dual_recover(dual, CAN_BUS_1);
        }

        /* 500ms ごとに両バスの統計と最新受信を出力 */
        if ((tick_cnt % 50) == 0) {
            can_status_t st0 = {0};
            can_status_t st1 = {0};
            dual_rx_summary_t snap = {0};

            taskENTER_CRITICAL(&s_rx_mux);
            snap = s_rx_summary;
            taskEXIT_CRITICAL(&s_rx_mux);

            if (can_dual_get_status(dual, CAN_BUS_0, &st0) == ESP_OK &&
                can_dual_get_status(dual, CAN_BUS_1, &st1) == ESP_OK) {
                ESP_LOGI(TAG, "[BUS0] tx_ok=%lu tx_fail=%lu rx=%lu drop=%lu err=%lu st=%d (last ID=0x%03X seq=%u)",
                         (unsigned long)st0.tx_success_count,
                         (unsigned long)st0.tx_fail_count,
                         (unsigned long)st0.rx_count,
                         (unsigned long)st0.rx_drop_count,
                         (unsigned long)st0.bus_err_count,
                         (int)st0.state,
                         snap.has_rx[CAN_BUS_0] ? snap.last_id[CAN_BUS_0] : 0U,
                         snap.has_rx[CAN_BUS_0] ? snap.last_seq[CAN_BUS_0] : 0U);
                ESP_LOGI(TAG, "[BUS1] tx_ok=%lu tx_fail=%lu rx=%lu drop=%lu err=%lu st=%d (last ID=0x%03X seq=%u)",
                         (unsigned long)st1.tx_success_count,
                         (unsigned long)st1.tx_fail_count,
                         (unsigned long)st1.rx_count,
                         (unsigned long)st1.rx_drop_count,
                         (unsigned long)st1.bus_err_count,
                         (int)st1.state,
                         snap.has_rx[CAN_BUS_1] ? snap.last_id[CAN_BUS_1] : 0U,
                         snap.has_rx[CAN_BUS_1] ? snap.last_seq[CAN_BUS_1] : 0U);

                if (st0.state == TWAI_ERROR_BUS_OFF) {
                    can_dual_recover(dual, CAN_BUS_0);
                }
                if (st1.state == TWAI_ERROR_BUS_OFF) {
                    can_dual_recover(dual, CAN_BUS_1);
                }
            }
        }

        seq++;
        tick_cnt++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
#endif
}
