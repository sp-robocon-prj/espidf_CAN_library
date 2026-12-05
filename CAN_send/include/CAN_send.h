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
#define CAN_SEND_STD_ID_MAX             (0x7FFU)

/** Classic CAN の最大データ長（バイト） */
#define CAN_SEND_MAX_DATA_LEN           (8U)

/** デフォルトの送信キュー深さ（一度に can_send_multi で送る最大件数以上に設定） */
#define CAN_SEND_DEFAULT_TX_QUEUE_DEPTH (16U)

/** CAN送信ハンドル */
typedef struct can_send_ctx_s *can_send_handle_t;

/**
 * @brief CAN送信コンポーネント初期化設定
 */
typedef struct {
    gpio_num_t tx_gpio;         /**< TWAI TX GPIOピン */
    gpio_num_t rx_gpio;         /**< TWAI RX GPIOピン */
    uint32_t bitrate;           /**< バス通信速度 [bps] (例: 500000, 1000000) */
    uint32_t tx_queue_depth;    /**< 送信キュー深さ (0指定時は CAN_SEND_DEFAULT_TX_QUEUE_DEPTH) */
    int8_t fail_retry_cnt;      /**< 送信失敗時リトライ回数 (0: シングルショット即配信[推奨] / -1: 無限リトライ / 1〜15: 回数制限) */
    bool enable_self_test;      /**< セルフテストモード (ACK不要・単体テスト用) */
    bool enable_loopback;       /**< ループバックモード (自分の送信フレームを受信) */
} can_send_config_t;

/**
 * @brief リアルタイム即配信向けデフォルト設定マクロ
 *        - fail_retry_cnt = 0（シングルショット：ACK不在でも再送で詰まらず古いデータを溜めない）
 */
#define CAN_SEND_CONFIG_DEFAULT(tx_pin, rx_pin, bus_bitrate) { \
    .tx_gpio = (tx_pin),                                       \
    .rx_gpio = (rx_pin),                                       \
    .bitrate = (bus_bitrate),                                  \
    .tx_queue_depth = CAN_SEND_DEFAULT_TX_QUEUE_DEPTH,         \
    .fail_retry_cnt = 0,                                       \
    .enable_self_test = false,                                 \
    .enable_loopback = false,                                  \
}

/**
 * @brief 送信するCANフレーム（標準11bit ID専用）
 */
typedef struct {
    uint16_t id;                            /**< 標準11bit CAN ID (0x000 〜 0x7FF) */
    uint8_t data[CAN_SEND_MAX_DATA_LEN];    /**< ペイロードデータ (最大8バイト) */
    uint8_t len;                            /**< データ長 (0 〜 8) */
    uint8_t priority;                       /**< 送信キュー優先度 (0 〜 255、大きい値ほど優先送信。通常は 0) */
    bool rtr;                               /**< リモートフレーム送信フラグ (通常は false) */
} can_send_frame_t;

/**
 * @brief CAN送信ノードの状態・統計情報
 */
typedef struct {
    twai_error_state_t state;   /**< 現在のエラー状態 (ACTIVE / WARNING / PASSIVE / BUS_OFF) */
    uint16_t tx_error_count;    /**< 送信エラーカウンタ (TEC) */
    uint16_t rx_error_count;    /**< 受信エラーカウンタ (REC) */
    uint32_t tx_queue_remaining;/**< 送信キュー残り空きスロット数 */
    uint32_t bus_err_count;     /**< 累計バスエラー回数 */
    uint32_t tx_success_count;  /**< 累計送信成功フレーム数 */
    uint32_t tx_fail_count;     /**< 累計送信失敗フレーム数 */
} can_send_status_t;

/**
 * @brief CAN送信ノードを初期化して有効化する
 *
 * @param[in]  config     初期化設定
 * @param[out] out_handle 生成されたハンドルを受け取るポインタ
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_INVALID_ARG: 引数不正
 *      - ESP_ERR_NO_MEM: メモリ不足
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_send_init(const can_send_config_t *config, can_send_handle_t *out_handle);

/**
 * @brief CAN送信ノードを停止してリソースを解放する
 *
 * @param[in] handle CAN送信ハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 不正なハンドル
 */
esp_err_t can_send_deinit(can_send_handle_t handle);

/**
 * @brief 標準IDフレームを1件、即座に送信キューへ投入する（非ブロッキング・待機なし）
 *
 * @note 拡張ID（id > 0x7FF）や 8バイトを超えるデータ長は ESP_ERR_INVALID_ARG を返します。
 *       データは内部送信プールへコピーされるため、呼び出し元のバッファは即座に破棄・上書き可能です。
 *
 * @param[in] handle CAN送信ハンドル
 * @param[in] frame  送信フレーム
 * @return
 *      - ESP_OK: 送信キュー投入成功
 *      - ESP_ERR_INVALID_ARG: 引数・ID範囲・データ長不正
 *      - ESP_ERR_INVALID_STATE: Bus-Off 状態
 *      - ESP_ERR_TIMEOUT: 送信キュー満杯（待機せず即返却）
 */
esp_err_t can_send_frame(can_send_handle_t handle, const can_send_frame_t *frame);

/**
 * @brief ID・データポインタ・データ長を指定して標準IDフレームを1件即送信する簡易関数（非ブロッキング）
 *
 * @param[in] handle CAN送信ハンドル
 * @param[in] id     標準11bit CAN ID (0x000 〜 0x7FF)
 * @param[in] data   送信データへのポインタ (len == 0 の場合は NULL 可)
 * @param[in] len    データ長 (0 〜 8)
 * @return esp_err_t
 */
esp_err_t can_send_data(can_send_handle_t handle, uint16_t id, const uint8_t *data, uint8_t len);

/**
 * @brief 複数の異なる標準ID・データをまとめて即座に送信キューへ投入する（非ブロッキング・待機なし）
 *
 * @note 投入前に全フレームの ID 範囲（<= 0x7FF）およびデータ長（<= 8）を事前検証します。
 *       tx_queue_depth は一度に送るフレーム数以上に設定してください。
 *
 * @param[in] handle CAN送信ハンドル
 * @param[in] frames 送信フレーム配列 (各要素に個別の ID・データ・長さを指定)
 * @param[in] count  配列のフレーム数 (1以上)
 * @return
 *      - ESP_OK: 全フレーム投入成功
 *      - ESP_ERR_INVALID_ARG: 引数・ID範囲・データ長不正
 *      - ESP_ERR_INVALID_STATE: Bus-Off 状態
 *      - ESP_ERR_TIMEOUT: 送信キュー満杯（待機せず即返却）
 */
esp_err_t can_send_multi(can_send_handle_t handle, const can_send_frame_t *frames, size_t count);

/**
 * @brief Bus-Off 状態からの復帰処理を開始する
 *
 * @param[in] handle CAN送信ハンドル
 * @return ESP_OK: 復帰開始 / ESP_ERR_INVALID_STATE: Bus-Off 状態ではない
 */
esp_err_t can_send_recover(can_send_handle_t handle);

/**
 * @brief 現在のノード状態と送信統計を取得する
 *
 * @param[in]  handle     CAN送信ハンドル
 * @param[out] out_status 状態・統計の格納先
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_send_get_status(can_send_handle_t handle, can_send_status_t *out_status);

#ifdef __cplusplus
}
#endif
