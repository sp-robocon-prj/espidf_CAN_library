#pragma once

#include <stdint.h>
#include "CAN.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file can_messages.h
 * @brief CAN 標準IDとペイロード構造体の共通定義
 *
 * 複数の ESP-IDF プロジェクト（メイン基板・サブ基板など）で通信する際は、
 * このヘッダファイルを共通コンポーネントや共有フォルダに置いて各プロジェクトから
 * #include することで、ID とデータ構造の食い違いを防げます。
 */

/* ===== 標準11bit CAN ID 定義 (0x000 〜 0x7FF) ===== */
#define CAN_ID_MOTOR_A      0x101U
#define CAN_ID_MOTOR_B      0x102U
#define CAN_ID_SENSOR_CMD   0x200U
#define CAN_ID_FEEDBACK_A   0x301U
#define CAN_ID_FEEDBACK_B   0x302U

/* ===== 各 ID のペイロード構造体定義（最大 8 バイト、CAN_PACKED でパディング無し） ===== */

/** ID: CAN_ID_MOTOR_A (0x101) */
typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t target_rpm;
    uint8_t mode;
} motor_a_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(motor_a_cmd_t);

/** ID: CAN_ID_MOTOR_B (0x102) */
typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t target_rpm;
    int16_t torque_limit;
    uint8_t flags;
} motor_b_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(motor_b_cmd_t);

/** ID: CAN_ID_SENSOR_CMD (0x200) */
typedef struct CAN_PACKED {
    uint8_t command;
    uint8_t seq;
} sensor_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(sensor_cmd_t);

/** ID: CAN_ID_FEEDBACK_A (0x301) / CAN_ID_FEEDBACK_B (0x302) */
typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t actual_rpm;
    uint8_t status;
} feedback_data_t;
CAN_STATIC_ASSERT_PAYLOAD(feedback_data_t);

#ifdef __cplusplus
}
#endif
