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
#define CAN_STD_ID_MAX              (0x7FFU)

/** 標準ID（11bit）の完全一致マスク (1=一致必須, 0=任意) */
#define CAN_STD_ID_MASK             (0x7FFU)

/** Classic CAN の最大データ長（バイト） */
#define CAN_MAX_DATA_LEN            (8U)

/** デフォルトの送信キュー深さ（一度に can_send_multi で送る最大件数以上に設定） */
#define CAN_DEFAULT_TX_QUEUE_DEPTH  (16U)

/** デフォルトの受信キュー深さ */
#define CAN_DEFAULT_RX_QUEUE_DEPTH  (32U)

/** 受信待機で無期限スリープ待機するためのタイムアウト指定値 */
#define CAN_WAIT_FOREVER            (UINT32_MAX)

/** 統合CANノードハンドル（1ハンドルで送信・受信・送受信両用に対応） */
typedef struct can_ctx_s *can_handle_t;

/**
 * @brief 受信フィルタ動作モード（標準11bit ID専用）
 */
typedef enum {
    CAN_FILTER_ACCEPT_ALL = 0,  /**< すべての標準IDを受信（拡張IDは常に除外） */
    CAN_FILTER_SINGLE,          /**< 単一ID（または ID + マスク）を受信 */
    CAN_FILTER_DUAL,            /**< Dual ID（2つの標準ID、または各 ID + マスク）を受信 */
    CAN_FILTER_NONE,            /**< 受信しない（送信専用ノードでRX負荷を抑えたい場合） */
} can_filter_mode_t;

/**
 * @brief 受信フィルタ設定（標準11bit ID専用）
 *
 * @note mask のビット定義: 1 = 該当ビットが一致必須, 0 = 任意（ドントケア）
 *       完全一致させる場合は CAN_STD_ID_MASK (0x7FF) を指定します。
 */
typedef struct {
    can_filter_mode_t mode; /**< フィルタモード */
    uint16_t id1;           /**< フィルタ1の標準ID (0x000 〜 0x7FF) */
    uint16_t mask1;         /**< フィルタ1のマスク (0x000 〜 0x7FF) */
    uint16_t id2;           /**< フィルタ2の標準ID (DUALモード時のみ使用: 0x000 〜 0x7FF) */
    uint16_t mask2;         /**< フィルタ2のマスク (DUALモード時のみ使用: 0x000 〜 0x7FF) */
} can_filter_config_t;

/** 全標準ID受信フィルタ設定マクロ */
#define CAN_FILTER_CONFIG_ACCEPT_ALL() { \
    .mode = CAN_FILTER_ACCEPT_ALL,       \
    .id1 = 0,                            \
    .mask1 = 0,                          \
    .id2 = 0,                            \
    .mask2 = 0,                          \
}

/** 受信無効フィルタ設定マクロ（送信専用ノード向け） */
#define CAN_FILTER_CONFIG_NONE() { \
    .mode = CAN_FILTER_NONE,       \
    .id1 = 0,                      \
    .mask1 = 0,                    \
    .id2 = 0,                      \
    .mask2 = 0,                    \
}

/** 単一標準ID 完全一致フィルタ設定マクロ */
#define CAN_FILTER_CONFIG_SINGLE_ID(target_id) { \
    .mode = CAN_FILTER_SINGLE,                   \
    .id1 = (target_id),                          \
    .mask1 = CAN_STD_ID_MASK,                    \
    .id2 = 0,                                    \
    .mask2 = 0,                                  \
}

/** 単一標準ID マスク指定フィルタ設定マクロ (mask: 1=一致必須, 0=任意) */
#define CAN_FILTER_CONFIG_SINGLE_MASK(target_id, id_mask) { \
    .mode = CAN_FILTER_SINGLE,                              \
    .id1 = (target_id),                                     \
    .mask1 = (id_mask),                                     \
    .id2 = 0,                                               \
    .mask2 = 0,                                             \
}

/** Dual ID 完全一致フィルタ設定マクロ（2つの標準IDを受信） */
#define CAN_FILTER_CONFIG_DUAL_ID(target_id1, target_id2) { \
    .mode = CAN_FILTER_DUAL,                                \
    .id1 = (target_id1),                                    \
    .mask1 = CAN_STD_ID_MASK,                               \
    .id2 = (target_id2),                                    \
    .mask2 = CAN_STD_ID_MASK,                               \
}

/** Dual ID マスク指定フィルタ設定マクロ（2つの標準ID＋各マスクを指定） */
#define CAN_FILTER_CONFIG_DUAL_MASK(target_id1, id_mask1, target_id2, id_mask2) { \
    .mode = CAN_FILTER_DUAL,                                                      \
    .id1 = (target_id1),                                                          \
    .mask1 = (id_mask1),                                                          \
    .id2 = (target_id2),                                                          \
    .mask2 = (id_mask2),                                                          \
}

/**
 * @brief 統合CANノード初期化設定
 */
typedef struct {
    gpio_num_t tx_gpio;         /**< TWAI TX GPIOピン (listen_only=true 時は GPIO_NUM_NC 可) */
    gpio_num_t rx_gpio;         /**< TWAI RX GPIOピン */
    uint32_t bitrate;           /**< バス通信速度 [bps] (例: 500000, 1000000) */
    uint32_t tx_queue_depth;    /**< 送信キュー深さ (0指定時は CAN_DEFAULT_TX_QUEUE_DEPTH) */
    uint32_t rx_queue_depth;    /**< 受信キュー深さ (0指定時は CAN_DEFAULT_RX_QUEUE_DEPTH) */
    int8_t fail_retry_cnt;      /**< 送信失敗時リトライ回数 (0: シングルショット即配信[デフォルト] / -1: 自動リトライ / 1〜15: 回数制限) */
    can_filter_config_t filter; /**< 受信フィルタ設定 (全受信 / 単一ID / Dual ID / 受信無効) */
    bool overwrite_on_full;     /**< true: 受信キュー満杯時に最古フレームを破棄して最新保持[推奨] / false: 新規を破棄 */
    bool listen_only;           /**< true: Listen-Only (送信・ACK返送なし)。通常は false */
    bool no_receive_rtr;        /**< true: リモートフレーム(RTR)を受信しない */
    bool enable_timestamp;      /**< true: 受信フレームにマイクロ秒タイムスタンプを付与 */
    bool enable_self_test;      /**< true: セルフテストモード (ACK不要・単体テスト用) */
    bool enable_loopback;       /**< true: ループバックモード (自分の送信フレームを受信) */
} can_config_t;

/**
 * @brief リアルタイム送受信向けデフォルト設定マクロ
 *        - fail_retry_cnt = 0（シングルショット即配信。複数台同時送信時のアービトレーション再送が必要な場合は -1 に変更可）
 *        - overwrite_on_full = true（受信キュー満杯時は最新データ優先）
 *        - filter = 全標準ID受信
 */
#define CAN_CONFIG_DEFAULT(tx_pin, rx_pin, bus_bitrate) { \
    .tx_gpio = (tx_pin),                                  \
    .rx_gpio = (rx_pin),                                  \
    .bitrate = (bus_bitrate),                             \
    .tx_queue_depth = CAN_DEFAULT_TX_QUEUE_DEPTH,         \
    .rx_queue_depth = CAN_DEFAULT_RX_QUEUE_DEPTH,         \
    .fail_retry_cnt = 0,                                  \
    .filter = CAN_FILTER_CONFIG_ACCEPT_ALL(),             \
    .overwrite_on_full = true,                            \
    .listen_only = false,                                 \
    .no_receive_rtr = false,                              \
    .enable_timestamp = false,                            \
    .enable_self_test = false,                            \
    .enable_loopback = false,                             \
}

/**
 * @brief 送受信共通のCANフレーム（標準11bit ID専用）
 */
typedef struct {
    uint16_t id;                    /**< 標準11bit CAN ID (0x000 〜 0x7FF) */
    uint8_t data[CAN_MAX_DATA_LEN]; /**< ペイロードデータ (最大8バイト) */
    uint8_t len;                    /**< データ長 (0 〜 8) */
    uint8_t priority;               /**< [送信用] 送信キュー優先度 (0 〜 255、大きい値ほど優先。通常は 0) */
    bool rtr;                       /**< リモートフレームフラグ (通常は false) */
    uint64_t timestamp_us;          /**< [受信用] 受信タイムスタンプ [us] (enable_timestamp=true 時) */
} can_frame_t;

/**
 * @brief CANノードの状態・送受信統計情報
 */
typedef struct {
    twai_error_state_t state;   /**< 現在のエラー状態 (ACTIVE / WARNING / PASSIVE / BUS_OFF) */
    uint16_t tx_error_count;    /**< 送信エラーカウンタ (TEC) */
    uint16_t rx_error_count;    /**< 受信エラーカウンタ (REC) */
    uint32_t tx_queue_remaining;/**< 送信キュー残り空きスロット数 */
    uint32_t rx_queue_waiting;  /**< 現在受信キューに溜まっている未読フレーム数 */
    uint32_t bus_err_count;     /**< 累計バスエラー回数 */
    uint32_t tx_success_count;  /**< 累計送信成功フレーム数 */
    uint32_t tx_fail_count;     /**< 累計送信失敗フレーム数 */
    uint32_t rx_count;          /**< 累計受信フレーム数（キュー投入成功数） */
    uint32_t rx_drop_count;     /**< 受信キュー満杯による破棄フレーム数 */
} can_status_t;

/**
 * @brief 統合CANノードを初期化して有効化する
 *
 * @param[in]  config     初期化設定（GPIO・ボーレート・フィルタ設定など）
 * @param[out] out_handle 生成されたハンドルを受け取るポインタ
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_INVALID_ARG: 引数・フィルタID範囲不正
 *      - ESP_ERR_NO_MEM: メモリ不足
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_init(const can_config_t *config, can_handle_t *out_handle);

/**
 * @brief CANノードを停止してリソースを解放する
 *
 * @note can_receive_wait() で待機中のタスクがある場合は、先に待機タスクを終了してから呼び出してください。
 *
 * @param[in] handle CANハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 不正なハンドル
 */
esp_err_t can_deinit(can_handle_t handle);

/**
 * @brief 標準IDフレームを1件、即座に送信キューへ投入する（非ブロッキング・待機なし）
 *
 * @note 拡張ID（id > 0x7FF）や 8バイトを超えるデータ長は ESP_ERR_INVALID_ARG を返します。
 *       データは内部送信プールへコピーされるため、呼び出し元のバッファは即座に破棄・上書き可能です。
 *
 * @param[in] handle CANハンドル
 * @param[in] frame  送信フレーム
 * @return
 *      - ESP_OK: 送信キュー投入成功
 *      - ESP_ERR_INVALID_ARG: 引数・ID範囲・データ長不正
 *      - ESP_ERR_INVALID_STATE: Bus-Off 状態
 *      - ESP_ERR_NOT_SUPPORTED: listen_only モードで初期化されている
 *      - ESP_ERR_TIMEOUT: 送信キュー満杯（待機せず即返却）
 */
esp_err_t can_send_frame(can_handle_t handle, const can_frame_t *frame);

/**
 * @brief ID・データポインタ・データ長を指定して標準IDフレームを1件即送信する簡易関数（非ブロッキング）
 *
 * @param[in] handle CANハンドル
 * @param[in] id     標準11bit CAN ID (0x000 〜 0x7FF)
 * @param[in] data   送信データへのポインタ (len == 0 の場合は NULL 可)
 * @param[in] len    データ長 (0 〜 8)
 * @return esp_err_t
 */
esp_err_t can_send_data(can_handle_t handle, uint16_t id, const uint8_t *data, uint8_t len);

/**
 * @brief 複数の異なる標準ID・データをまとめて即座に送信キューへ投入する（非ブロッキング・待機なし）
 *
 * @note 投入前に全フレームの ID 範囲（<= 0x7FF）・データ長（<= 8）・Bus-Off 状態・キュー空き数を事前検証します。
 *       空き不足時は部分送信を行わず即座に ESP_ERR_TIMEOUT を返します。
 *       tx_queue_depth は一度に送るフレーム数以上に設定してください。
 *
 * @param[in] handle CANハンドル
 * @param[in] frames 送信フレーム配列 (各要素に個別の ID・データ・長さを指定)
 * @param[in] count  配列のフレーム数 (1以上)
 * @return
 *      - ESP_OK: 全フレーム投入成功
 *      - ESP_ERR_INVALID_ARG: 引数・ID範囲・データ長不正
 *      - ESP_ERR_INVALID_STATE: Bus-Off 状態
 *      - ESP_ERR_NOT_SUPPORTED: listen_only モードで初期化されている
 *      - ESP_ERR_TIMEOUT: 送信キュー空き不足（待機せず即返却）
 */
esp_err_t can_send_multi(can_handle_t handle, const can_frame_t *frames, size_t count);

/**
 * @brief 受信キューから標準IDフレームを1件取り出す（タイムアウト指定待機対応）
 *
 * @note timeout_ms に CAN_WAIT_FOREVER を指定するとフレーム到着までスリープ待機し、
 *       到着直後に起床して即返却します（受信専用タスクでのイベント駆動向け）。
 *       timeout_ms に 0 を指定すると待機せず即座に返却します（非ブロッキング）。
 *
 * @param[in]  handle     CANハンドル
 * @param[out] out_frame  受信フレームの格納先
 * @param[in]  timeout_ms 最大待機時間 [ms] (0: 待機なし / CAN_WAIT_FOREVER: 無期限待機)
 * @return
 *      - ESP_OK: 受信フレームを取得
 *      - ESP_ERR_TIMEOUT: タイムアウト（未読フレームなし）
 *      - ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_receive_wait(can_handle_t handle, can_frame_t *out_frame, uint32_t timeout_ms);

/**
 * @brief 受信キュー内の未読フレームをすべて破棄する
 *
 * @param[in] handle CANハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_receive_clear_queue(can_handle_t handle);

/**
 * @brief 実行中に受信フィルタ設定（全受信 / 単一ID / Dual ID / 受信無効）を変更する
 *
 * @note 内部で一時的にノードを停止→フィルタ再設定→再有効化を行います。
 *
 * @param[in] handle CANハンドル
 * @param[in] filter 新しいフィルタ設定
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_INVALID_ARG: 引数・フィルタID範囲不正
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_reconfig_filter(can_handle_t handle, const can_filter_config_t *filter);

/**
 * @brief Bus-Off 状態からの復帰処理を開始する
 *
 * @param[in] handle CANハンドル
 * @return ESP_OK: 復帰開始 / ESP_ERR_INVALID_STATE: Bus-Off 状態ではない
 */
esp_err_t can_recover(can_handle_t handle);

/**
 * @brief 現在のノード状態と送受信統計を取得する
 *
 * @param[in]  handle     CANハンドル
 * @param[out] out_status 状態・統計の格納先
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_get_status(can_handle_t handle, can_status_t *out_status);

#ifdef __cplusplus
}
#endif
