#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 標準ID（11bit）の最大値（拡張IDは使用しない） */
#define CAN_RECEIVE_STD_ID_MAX              (0x7FFU)

/** 標準ID（11bit）の完全一致マスク (1=一致必須, 0=任意) */
#define CAN_RECEIVE_STD_ID_MASK             (0x7FFU)

/** Classic CAN の最大データ長（バイト） */
#define CAN_RECEIVE_MAX_DATA_LEN            (8U)

/** デフォルトの受信キュー深さ */
#define CAN_RECEIVE_DEFAULT_RX_QUEUE_DEPTH  (32U)

/** CAN受信ハンドル */
typedef struct can_receive_ctx_s *can_receive_handle_t;

/**
 * @brief 受信フィルタ動作モード（標準11bit ID専用）
 */
typedef enum {
    CAN_RECEIVE_FILTER_ACCEPT_ALL = 0,  /**< すべての標準IDを受信（拡張IDは常に除外） */
    CAN_RECEIVE_FILTER_SINGLE,          /**< 単一ID（または ID + マスク）を受信 */
    CAN_RECEIVE_FILTER_DUAL,            /**< Dual ID（2つの標準ID、または各 ID + マスク）を受信 */
} can_receive_filter_mode_t;

/**
 * @brief 受信フィルタ設定（標準11bit ID専用）
 *
 * @note mask のビット定義: 1 = 該当ビットが一致必須, 0 = 任意（ドントケア）
 *       完全一致させる場合は CAN_RECEIVE_STD_ID_MASK (0x7FF) を指定します。
 */
typedef struct {
    can_receive_filter_mode_t mode; /**< フィルタモード */
    uint16_t id1;                   /**< フィルタ1の標準ID (0x000 〜 0x7FF) */
    uint16_t mask1;                 /**< フィルタ1のマスク (0x000 〜 0x7FF) */
    uint16_t id2;                   /**< フィルタ2の標準ID (DUALモード時のみ使用: 0x000 〜 0x7FF) */
    uint16_t mask2;                 /**< フィルタ2のマスク (DUALモード時のみ使用: 0x000 〜 0x7FF) */
} can_receive_filter_config_t;

/** 全標準ID受信フィルタ設定マクロ */
#define CAN_RECEIVE_FILTER_CONFIG_ACCEPT_ALL() { \
    .mode = CAN_RECEIVE_FILTER_ACCEPT_ALL,       \
    .id1 = 0,                                    \
    .mask1 = 0,                                  \
    .id2 = 0,                                    \
    .mask2 = 0,                                  \
}

/** 単一標準ID 完全一致フィルタ設定マクロ */
#define CAN_RECEIVE_FILTER_CONFIG_SINGLE_ID(target_id) { \
    .mode = CAN_RECEIVE_FILTER_SINGLE,                   \
    .id1 = (target_id),                                  \
    .mask1 = CAN_RECEIVE_STD_ID_MASK,                    \
    .id2 = 0,                                            \
    .mask2 = 0,                                          \
}

/** 単一標準ID マスク指定フィルタ設定マクロ (mask: 1=一致必須, 0=任意) */
#define CAN_RECEIVE_FILTER_CONFIG_SINGLE_MASK(target_id, id_mask) { \
    .mode = CAN_RECEIVE_FILTER_SINGLE,                              \
    .id1 = (target_id),                                             \
    .mask1 = (id_mask),                                             \
    .id2 = 0,                                                       \
    .mask2 = 0,                                                     \
}

/** Dual ID 完全一致フィルタ設定マクロ（2つの標準IDを受信） */
#define CAN_RECEIVE_FILTER_CONFIG_DUAL_ID(target_id1, target_id2) { \
    .mode = CAN_RECEIVE_FILTER_DUAL,                                \
    .id1 = (target_id1),                                            \
    .mask1 = CAN_RECEIVE_STD_ID_MASK,                               \
    .id2 = (target_id2),                                            \
    .mask2 = CAN_RECEIVE_STD_ID_MASK,                               \
}

/** Dual ID マスク指定フィルタ設定マクロ（2つの標準ID＋各マスクを指定） */
#define CAN_RECEIVE_FILTER_CONFIG_DUAL_MASK(target_id1, id_mask1, target_id2, id_mask2) { \
    .mode = CAN_RECEIVE_FILTER_DUAL,                                                      \
    .id1 = (target_id1),                                                                  \
    .mask1 = (id_mask1),                                                                  \
    .id2 = (target_id2),                                                                  \
    .mask2 = (id_mask2),                                                                  \
}

/**
 * @brief CAN受信コンポーネント初期化設定
 */
typedef struct {
    gpio_num_t tx_gpio;                 /**< TWAI TX GPIOピン (listen_only=true 時は GPIO_NUM_NC 可) */
    gpio_num_t rx_gpio;                 /**< TWAI RX GPIOピン */
    uint32_t bitrate;                   /**< バス通信速度 [bps] (例: 500000, 1000000) */
    uint32_t rx_queue_depth;            /**< 受信キュー深さ (0指定時は CAN_RECEIVE_DEFAULT_RX_QUEUE_DEPTH) */
    can_receive_filter_config_t filter; /**< 受信フィルタ設定 (全受信 / 単一ID / Dual ID) */
    bool overwrite_on_full;             /**< true: キュー満杯時に最古フレームを破棄して最新を保持[推奨] / false: 新規を破棄 */
    bool listen_only;                   /**< true: Listen-Only (ACK返送なし)。1対1通信など通常は false */
    bool no_receive_rtr;                /**< true: リモートフレーム(RTR)を受信しない */
    bool enable_timestamp;              /**< true: 受信フレームにマイクロ秒タイムスタンプを付与 */
} can_receive_config_t;

/**
 * @brief リアルタイム受信向けデフォルト設定マクロ（全標準ID受信・Normalモード・満杯時最新優先）
 */
#define CAN_RECEIVE_CONFIG_DEFAULT(tx_pin, rx_pin, bus_bitrate) { \
    .tx_gpio = (tx_pin),                                          \
    .rx_gpio = (rx_pin),                                          \
    .bitrate = (bus_bitrate),                                     \
    .rx_queue_depth = CAN_RECEIVE_DEFAULT_RX_QUEUE_DEPTH,         \
    .filter = CAN_RECEIVE_FILTER_CONFIG_ACCEPT_ALL(),             \
    .overwrite_on_full = true,                                    \
    .listen_only = false,                                         \
    .no_receive_rtr = false,                                      \
    .enable_timestamp = false,                                    \
}

/**
 * @brief 受信したCANフレーム（標準11bit ID専用）
 */
typedef struct {
    uint16_t id;                            /**< 標準11bit CAN ID (0x000 〜 0x7FF) */
    uint8_t data[CAN_RECEIVE_MAX_DATA_LEN]; /**< 受信データ (最大8バイト) */
    uint8_t len;                            /**< 受信データ長 (0 〜 8) */
    bool rtr;                               /**< リモートフレームフラグ */
    uint64_t timestamp_us;                  /**< 受信タイムスタンプ [us] (enable_timestamp=true 時) */
} can_receive_frame_t;

/**
 * @brief CAN受信ノードの状態・統計情報
 */
typedef struct {
    twai_error_state_t state;   /**< 現在のエラー状態 (ACTIVE / WARNING / PASSIVE / BUS_OFF) */
    uint16_t tx_error_count;    /**< 送信エラーカウンタ (TEC) */
    uint16_t rx_error_count;    /**< 受信エラーカウンタ (REC) */
    uint32_t bus_err_count;     /**< 累計バスエラー回数 */
    uint32_t rx_count;          /**< 累計受信フレーム数（キュー投入成功数） */
    uint32_t rx_drop_count;     /**< キュー満杯による破棄フレーム数 */
    uint32_t rx_queue_waiting;  /**< 現在キューに溜まっている未読フレーム数 */
} can_receive_status_t;

/**
 * @brief CAN受信ノードを初期化して有効化する
 *
 * @param[in]  config     初期化設定（フィルタ設定を含む）
 * @param[out] out_handle 生成されたハンドルを受け取るポインタ
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_INVALID_ARG: 引数・フィルタID範囲不正
 *      - ESP_ERR_NO_MEM: メモリ不足
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_receive_init(const can_receive_config_t *config, can_receive_handle_t *out_handle);

/**
 * @brief CAN受信ノードを停止してリソースを解放する
 *
 * @param[in] handle CAN受信ハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 不正なハンドル
 */
esp_err_t can_receive_deinit(can_receive_handle_t handle);

/**
 * @brief 受信キューから標準IDフレームを1件即座に取り出す（非ブロッキング・待機なし）
 *
 * @param[in]  handle    CAN受信ハンドル
 * @param[out] out_frame 受信フレームの格納先
 * @return
 *      - ESP_OK: 受信フレームを取得
 *      - ESP_ERR_NOT_FOUND: 未読フレームなし（待機せず即返却）
 *      - ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_receive_read(can_receive_handle_t handle, can_receive_frame_t *out_frame);

/**
 * @brief 実行中に受信フィルタ設定（全受信 / 単一ID / Dual ID）を変更する
 *
 * @note 内部で一時的にノードを停止→フィルタ再設定→再有効化を行います。
 *
 * @param[in] handle CAN受信ハンドル
 * @param[in] filter 新しいフィルタ設定
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_INVALID_ARG: 引数・フィルタID範囲不正
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_receive_reconfig_filter(can_receive_handle_t handle, const can_receive_filter_config_t *filter);

/**
 * @brief 受信キュー内の未読フレームをすべて破棄する
 *
 * @param[in] handle CAN受信ハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_receive_clear_queue(can_receive_handle_t handle);

/**
 * @brief Bus-Off 状態からの復帰処理を開始する
 *
 * @param[in] handle CAN受信ハンドル
 * @return ESP_OK: 復帰開始 / ESP_ERR_INVALID_STATE: Bus-Off 状態ではない
 */
esp_err_t can_receive_recover(can_receive_handle_t handle);

/**
 * @brief 現在のノード状態と受信統計を取得する
 *
 * @param[in]  handle     CAN受信ハンドル
 * @param[out] out_status 状態・統計の格納先
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_receive_get_status(can_receive_handle_t handle, can_receive_status_t *out_status);

#ifdef __cplusplus
}
#endif
