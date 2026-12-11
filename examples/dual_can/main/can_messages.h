#pragma once

#include <stdint.h>
#include "CAN.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file can_messages.h
 * @brief Dual CAN サンプル用の標準ID・ペイロード構造体定義
 */

/* CAN_BUS_0 用（例: モータ系統） */
#define CAN0_ID_MOTOR_CMD       0x101U
#define CAN0_ID_MOTOR_FB        0x181U

/* CAN_BUS_1 用（例: センサ・機構系統） */
#define CAN1_ID_SENSOR_CMD      0x201U
#define CAN1_ID_SENSOR_DATA     0x281U

typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t target_rpm;
    uint8_t mode;
} motor_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(motor_cmd_t);

typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t actual_rpm;
    uint8_t status;
} motor_fb_t;
CAN_STATIC_ASSERT_PAYLOAD(motor_fb_t);

typedef struct CAN_PACKED {
    uint8_t seq;
    uint8_t command;
} sensor_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(sensor_cmd_t);

typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t value_a;
    int16_t value_b;
    uint8_t flags;
} sensor_data_t;
CAN_STATIC_ASSERT_PAYLOAD(sensor_data_t);

#ifdef __cplusplus
}
#endif
