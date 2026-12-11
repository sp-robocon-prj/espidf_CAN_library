#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_err.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "soc/soc_caps.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 標準ID（11bit）の最大値（拡張IDは使用しない） */
#define CAN_STD_ID_MAX              (0x7FFU)

/** 標準ID（11bit）の完全一致マスク (1=一致必須, 0=任意) */
#define CAN_STD_ID_MASK             (0x7FFU)

/** Classic CAN の最大データ長（バイト） */
#define CAN_MAX_DATA_LEN            (8U)

/**
 * @brief CAN ペイロード構造体のパディングを抑止する属性マクロ
 *
 * @note 構造体メンバ間のパディングを無くし、マイコン間でのレイアウトずれと
 *       8バイト上限の意図しない超過を防ぎます。
 *       例:
 *       typedef struct CAN_PACKED {
 *           uint8_t seq;
 *           int16_t target_rpm;
 *           uint8_t mode;
 *       } motor_cmd_t;
 */
#define CAN_PACKED                  __attribute__((packed))

/**
 * @brief 構造体（または変数）のサイズが CAN 最大データ長（8バイト）以下であることをコンパイル時に検証する
 */
#ifdef __cplusplus
#define CAN_STATIC_ASSERT_PAYLOAD(type_or_expr) \
    static_assert(sizeof(type_or_expr) <= CAN_MAX_DATA_LEN, \
                  "CAN payload struct must be <= 8 bytes (CAN_MAX_DATA_LEN)")
#else
#define CAN_STATIC_ASSERT_PAYLOAD(type_or_expr) \
    _Static_assert(sizeof(type_or_expr) <= CAN_MAX_DATA_LEN, \
                   "CAN payload struct must be <= 8 bytes (CAN_MAX_DATA_LEN)")
#endif

/** 内部用: 式の中で構造体サイズ <= 8バイトをコンパイル時検証するマクロ */
#define CAN_INTERNAL_CHECK_STRUCT_SIZE(ptr) \
    ((void)sizeof(char[(sizeof(*(ptr)) <= CAN_MAX_DATA_LEN) ? 1 : -1]))

/** デフォルトの送信キュー深さ（一度に can_send_multi で送る最大件数以上に設定） */
#define CAN_DEFAULT_TX_QUEUE_DEPTH  (16U)

/** デフォルトの受信キュー深さ */
#define CAN_DEFAULT_RX_QUEUE_DEPTH  (32U)

/** 受信待機で無期限スリープ待機するためのタイムアウト指定値 */
#define CAN_WAIT_FOREVER            (UINT32_MAX)

/** ターゲットが搭載するハードウェア TWAI (CAN) コントローラ数 */
#define CAN_MAX_CONTROLLERS         ((size_t)SOC_TWAI_CONTROLLER_NUM)

/** Dual CAN（2系統の同時利用）対応フラグ (1: 対応 / 0: 非対応) */
#define CAN_DUAL_SUPPORTED          (SOC_TWAI_CONTROLLER_NUM >= 2)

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
    int8_t fail_retry_cnt;      /**< 送信失敗時リトライ回数 (-1: 自動リトライ[デフォルト] / 0: シングルショット / 1〜15: 回数制限) */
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
 *        - fail_retry_cnt = -1（自動リトライ。複数台同時送信時のアービトレーション負けでも欠損せず再送。相手未接続時のキュー溜まりを抑えたい場合は 0 や 3〜5 に変更可）
 *        - overwrite_on_full = true（受信キュー満杯時は最新データ優先）
 *        - filter = 全標準ID受信
 */
#define CAN_CONFIG_DEFAULT(tx_pin, rx_pin, bus_bitrate) { \
    .tx_gpio = (tx_pin),                                  \
    .rx_gpio = (rx_pin),                                  \
    .bitrate = (bus_bitrate),                             \
    .tx_queue_depth = CAN_DEFAULT_TX_QUEUE_DEPTH,         \
    .rx_queue_depth = CAN_DEFAULT_RX_QUEUE_DEPTH,         \
    .fail_retry_cnt = -1,                                 \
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
 * @note ESP32-C6 / C5 / P4 / S31 など複数 TWAI コントローラ搭載ターゲットでは、
 *       別々の GPIO 設定で本関数を複数回呼び出すことで複数系統を独立して動作させることも可能です。
 *       2系統の同時初期化・ピン衝突検証・1タスク統合受信を行う場合は can_dual_init() を推奨します。
 *
 * @param[in]  config     初期化設定（GPIO・ボーレート・フィルタ設定など）
 * @param[out] out_handle 生成されたハンドルを受け取るポインタ
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_INVALID_ARG: 引数・フィルタID範囲不正
 *      - ESP_ERR_NO_MEM: メモリ不足
 *      - ESP_ERR_NOT_FOUND: 利用可能なハードウェア TWAI コントローラがない（上限超過）
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_init(const can_config_t *config, can_handle_t *out_handle);

/**
 * @brief CANノードを停止してリソースを解放する
 *
 * @note can_receive_wait() で待機中のタスクがある場合は、先に待機タスクを終了してから呼び出してください。
 *       can_dual_init() で生成したバスハンドルには直接呼び出さず、can_dual_deinit() を使用してください。
 *
 * @param[in] handle CANハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 不正なハンドル / ESP_ERR_INVALID_STATE: Dual CAN 管理下のハンドル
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
 * @brief 任意の生データから送信用 can_frame_t を生成する（can_send_multi の配列初期化向け）
 *
 * @note 通常は型・サイズを自動検証する can_frame_from_struct() マクロを使用してください。
 */
static inline can_frame_t can_frame_from_raw(uint16_t id, const void *data, size_t len)
{
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = id;
    if (len <= CAN_MAX_DATA_LEN) {
        frame.len = (uint8_t)len;
        if (data != NULL && len > 0U) {
            memcpy(frame.data, data, len);
        }
    } else {
        /* 送信時バリデーション（validate_tx_frame）で確実に ESP_ERR_INVALID_ARG にする */
        frame.len = (uint8_t)(CAN_MAX_DATA_LEN + 1U);
    }
    return frame;
}

/**
 * @brief 任意の構造体（8バイト以下）から送信用 can_frame_t を生成する
 *
 * @note 構造体サイズが 8バイトを超える場合はコンパイルエラーになります。
 *       can_send_multi() 用の配列初期化子に直接記述できます。
 *       例: can_frame_t batch[] = { can_frame_from_struct(0x101, &motor_cmd) };
 *       ※ 異なるエンディアンの機器間ではバイトオーダーに注意してください（ESP32 はリトルエンディアン）。
 *
 * @param id         標準11bit CAN ID (0x000 〜 0x7FF)
 * @param struct_ptr 送信する構造体へのポインタ（例: &cmd）
 * @return 生成された can_frame_t
 */
#define can_frame_from_struct(id, struct_ptr) \
    (CAN_INTERNAL_CHECK_STRUCT_SIZE(struct_ptr), \
     can_frame_from_raw((id), (struct_ptr), sizeof(*(struct_ptr))))

/**
 * @brief 任意の生データを送信用 can_frame_t にパックする（通常は can_frame_pack() を使用）
 *
 * @param[out] out_frame 出力先フレーム
 * @param[in]  id        標準11bit CAN ID (0x000 〜 0x7FF)
 * @param[in]  data      元データへのポインタ (len == 0 の場合は NULL 可)
 * @param[in]  len       データ長 (0 〜 8)
 * @return ESP_OK / ESP_ERR_INVALID_ARG
 */
esp_err_t can_frame_pack_raw(can_frame_t *out_frame, uint16_t id, const void *data, size_t len);

/**
 * @brief 任意の構造体（8バイト以下）を送信用 can_frame_t にパックする
 *
 * @note 構造体サイズが 8バイトを超える場合はコンパイルエラーになります。
 *
 * @param out_frame  出力先の can_frame_t ポインタ
 * @param id         標準11bit CAN ID (0x000 〜 0x7FF)
 * @param struct_ptr 送信する構造体へのポインタ
 * @return ESP_OK / ESP_ERR_INVALID_ARG
 */
#define can_frame_pack(out_frame, id, struct_ptr) \
    (CAN_INTERNAL_CHECK_STRUCT_SIZE(struct_ptr), \
     can_frame_pack_raw((out_frame), (id), (struct_ptr), sizeof(*(struct_ptr))))

/**
 * @brief 受信した can_frame_t から指定サイズのデータを取り出す（通常は can_frame_unpack() を使用）
 *
 * @note RTR フレームは ESP_ERR_INVALID_ARG、受信データ長と expected_len の不一致は ESP_ERR_INVALID_SIZE を返します。
 *
 * @param[in]  frame        受信フレーム
 * @param[out] out_data     展開先バッファへのポインタ
 * @param[in]  expected_len 期待するデータ長（0 〜 8）
 * @return
 *      - ESP_OK: 展開成功
 *      - ESP_ERR_INVALID_ARG: 引数不正または RTR フレーム
 *      - ESP_ERR_INVALID_SIZE: 受信フレームの len と expected_len が一致しない
 */
esp_err_t can_frame_unpack_raw(const can_frame_t *frame, void *out_data, size_t expected_len);

/**
 * @brief 受信した can_frame_t を構造体（8バイト以下）へ展開する（サイズ一致検証付き）
 *
 * @note 構造体サイズが 8バイトを超える場合はコンパイルエラーになります。
 *       受信データ長（frame->len）と sizeof(*out_struct_ptr) が一致しない場合は ESP_ERR_INVALID_SIZE を返します。
 *
 * @param frame          受信した can_frame_t へのポインタ
 * @param out_struct_ptr 展開先の構造体へのポインタ
 * @return ESP_OK / ESP_ERR_INVALID_ARG / ESP_ERR_INVALID_SIZE
 */
#define can_frame_unpack(frame, out_struct_ptr) \
    (CAN_INTERNAL_CHECK_STRUCT_SIZE(out_struct_ptr), \
     can_frame_unpack_raw((frame), (out_struct_ptr), sizeof(*(out_struct_ptr))))

/**
 * @brief 任意の生データを指定IDで即送信する（通常は can_send_struct() を使用）
 */
esp_err_t can_send_struct_raw(can_handle_t handle, uint16_t id, const void *data, size_t len);

/**
 * @brief 任意の構造体（8バイト以下）を指定した標準IDで即送信する（非ブロッキング・待機なし）
 *
 * @note 構造体サイズが 8バイトを超える場合はコンパイルエラーになります。
 *
 * @param handle     CANハンドル
 * @param id         標準11bit CAN ID (0x000 〜 0x7FF)
 * @param struct_ptr 送信する構造体へのポインタ（例: &cmd）
 * @return esp_err_t（can_send_frame と同じ）
 */
#define can_send_struct(handle, id, struct_ptr) \
    (CAN_INTERNAL_CHECK_STRUCT_SIZE(struct_ptr), \
     can_send_struct_raw((handle), (id), (struct_ptr), sizeof(*(struct_ptr))))

/**
 * @brief 受信キューから1フレーム取り出して指定サイズのバッファへ展開する（通常は can_receive_struct_wait() を使用）
 */
esp_err_t can_receive_struct_wait_raw(can_handle_t handle, uint16_t *out_id,
                                      void *out_data, size_t expected_len,
                                      uint32_t timeout_ms);

/**
 * @brief 受信キューから1フレーム取り出して構造体（8バイト以下）へ直接展開する
 *
 * @note 単一ID受信や同一構造体フォーマットの受信に便利です。
 *       複数IDで異なる構造体を受信する場合は can_receive_wait() + switch(frame.id) + can_frame_unpack() を使用してください。
 *
 * @param handle         CANハンドル
 * @param out_id         受信した標準IDの格納先（不要な場合は NULL 可）
 * @param out_struct_ptr 展開先の構造体へのポインタ
 * @param timeout_ms     最大待機時間 [ms] (0: 待機なし / CAN_WAIT_FOREVER: 無期限待機)
 * @return
 *      - ESP_OK: 受信・展開成功
 *      - ESP_ERR_TIMEOUT: タイムアウト（未読フレームなし）
 *      - ESP_ERR_INVALID_SIZE: 受信データ長と構造体サイズが不一致（out_id には受信IDが格納されます）
 *      - ESP_ERR_INVALID_ARG: 引数不正または RTR フレーム
 */
#define can_receive_struct_wait(handle, out_id, out_struct_ptr, timeout_ms) \
    (CAN_INTERNAL_CHECK_STRUCT_SIZE(out_struct_ptr), \
     can_receive_struct_wait_raw((handle), (out_id), (out_struct_ptr), sizeof(*(out_struct_ptr)), (timeout_ms)))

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

/* ============================================================================
 * Dual CAN API（ESP32-C6 / ESP32-C5 / ESP32-P4 / ESP32-S31 など 2系統対応チップ向け）
 * ============================================================================ */

/** Dual CAN バス識別子 */
typedef enum {
    CAN_BUS_0 = 0,      /**< 1系統目の CAN バス */
    CAN_BUS_1 = 1,      /**< 2系統目の CAN バス */
    CAN_BUS_COUNT = 2,  /**< Dual CAN のバス数 */
} can_bus_id_t;

/** Dual CAN ハンドル（2系統の CAN ノードをまとめて管理） */
typedef struct can_dual_ctx_s *can_dual_handle_t;

/**
 * @brief Dual CAN 初期化設定（CAN_BUS_0 / CAN_BUS_1 の個別設定）
 *
 * @note 各バスで異なるボーレート・受信フィルタ・リトライ回数を独立して設定できます。
 */
typedef struct {
    can_config_t bus[CAN_BUS_COUNT]; /**< 各バスの初期化設定 */
} can_dual_config_t;

/**
 * @brief Dual CAN デフォルト設定マクロ（CAN_BUS_0 と CAN_BUS_1 のピン・ボーレートを一括指定）
 */
#define CAN_DUAL_CONFIG_DEFAULT(tx0, rx0, bitrate0, tx1, rx1, bitrate1) { \
    .bus = {                                                              \
        CAN_CONFIG_DEFAULT((tx0), (rx0), (bitrate0)),                     \
        CAN_CONFIG_DEFAULT((tx1), (rx1), (bitrate1)),                     \
    },                                                                    \
}

/**
 * @brief Dual CAN（2系統の CAN トランシーバー）を一括初期化して有効化する
 *
 * @note 初期化前に2系統間の GPIO ピン衝突を検証し、片方の初期化に失敗した場合は
 *       もう片方も確実に解放（ロールバック）します。
 *       1コントローラのみのターゲット（CAN_DUAL_SUPPORTED == 0）では ESP_ERR_NOT_SUPPORTED を返します。
 *
 * @param[in]  config     2系統分の初期化設定
 * @param[out] out_handle 生成された Dual CAN ハンドルを受け取るポインタ
 * @return
 *      - ESP_OK: 成功
 *      - ESP_ERR_NOT_SUPPORTED: ターゲットが Dual CAN 非対応（SOC_TWAI_CONTROLLER_NUM < 2）
 *      - ESP_ERR_INVALID_ARG: 引数不正または GPIO ピン重複
 *      - ESP_ERR_NOT_FOUND: 利用可能なハードウェア TWAI コントローラが不足
 *      - ESP_ERR_NO_MEM: メモリ不足
 *      - その他 ESP-IDF TWAI エラーコード
 */
esp_err_t can_dual_init(const can_dual_config_t *config, can_dual_handle_t *out_handle);

/**
 * @brief Dual CAN の2系統をすべて停止してリソースを解放する
 *
 * @note can_dual_receive_wait() または個別バスの can_receive_wait() で待機中のタスクがある場合は、
 *       先に待機タスクを終了してから呼び出してください。
 *
 * @param[in] handle Dual CAN ハンドル
 * @return ESP_OK: 成功 / ESP_ERR_INVALID_ARG: 不正なハンドル
 */
esp_err_t can_dual_deinit(can_dual_handle_t handle);

/**
 * @brief Dual CAN から指定バスの個別 can_handle_t を取得する
 *
 * @note 取得したハンドルは既存の can_send_*() / can_receive_wait() / can_reconfig_filter() 等でそのまま使用できます。
 *       ただし解放は必ず can_dual_deinit() で行ってください（個別の can_deinit() は不可）。
 *
 * @param[in] handle Dual CAN ハンドル
 * @param[in] bus_id バス識別子 (CAN_BUS_0 または CAN_BUS_1)
 * @return 個別の CAN ハンドル（引数不正時は NULL）
 */
can_handle_t can_dual_get_bus(can_dual_handle_t handle, can_bus_id_t bus_id);

/**
 * @brief 指定バスへ標準IDフレームを1件即送信する（非ブロッキング）
 */
esp_err_t can_dual_send_frame(can_dual_handle_t handle, can_bus_id_t bus_id, const can_frame_t *frame);

/**
 * @brief 指定バスへ ID・データポインタ・長さ指定で1件即送信する（非ブロッキング）
 */
esp_err_t can_dual_send_data(can_dual_handle_t handle, can_bus_id_t bus_id,
                             uint16_t id, const uint8_t *data, uint8_t len);

/**
 * @brief 指定バスへ複数フレームを一括即送信する（非ブロッキング）
 */
esp_err_t can_dual_send_multi(can_dual_handle_t handle, can_bus_id_t bus_id,
                              const can_frame_t *frames, size_t count);

/**
 * @brief 指定バスへ生データを即送信する（通常は can_dual_send_struct() を使用）
 */
esp_err_t can_dual_send_struct_raw(can_dual_handle_t handle, can_bus_id_t bus_id,
                                   uint16_t id, const void *data, size_t len);

/**
 * @brief 指定バスへ任意の構造体（8バイト以下）を即送信する（非ブロッキング）
 */
#define can_dual_send_struct(handle, bus_id, id, struct_ptr) \
    (CAN_INTERNAL_CHECK_STRUCT_SIZE(struct_ptr), \
     can_dual_send_struct_raw((handle), (bus_id), (id), (struct_ptr), sizeof(*(struct_ptr))))

/**
 * @brief 受信したフレームを別のバスへそのまま転送する（ゲートウェイ／ブリッジ用途・非ブロッキング）
 *
 * @param[in] handle Dual CAN ハンドル
 * @param[in] to_bus 転送先バス (CAN_BUS_0 または CAN_BUS_1)
 * @param[in] frame  転送するフレーム
 * @return esp_err_t（can_send_frame と同じ）
 */
esp_err_t can_dual_forward(can_dual_handle_t handle, can_bus_id_t to_bus, const can_frame_t *frame);

/**
 * @brief CAN_BUS_0 / CAN_BUS_1 の両方から1フレーム到着をイベント駆動待機して取り出す
 *
 * @note 1つの受信タスクで2系統を同時に待ち受けできます。
 *       各バスの受信キューは独立しているため、片方が高負荷でももう片方のフレームが押し出されません。
 *       また内部でラウンドロビン取得を行うため、片方のバスが連続受信してももう片方が飢餓状態になりません。
 *
 * @param[in]  handle     Dual CAN ハンドル
 * @param[out] out_bus    受信元のバス識別子格納先 (不要な場合は NULL 可)
 * @param[out] out_frame  受信フレームの格納先
 * @param[in]  timeout_ms 最大待機時間 [ms] (0: 待機なし / CAN_WAIT_FOREVER: 無期限待機)
 * @return
 *      - ESP_OK: 受信フレームを取得
 *      - ESP_ERR_TIMEOUT: タイムアウト（両バスとも未読フレームなし）
 *      - ESP_ERR_INVALID_ARG: 引数不正
 */
esp_err_t can_dual_receive_wait(can_dual_handle_t handle, can_bus_id_t *out_bus,
                                can_frame_t *out_frame, uint32_t timeout_ms);

/**
 * @brief 指定バスの受信キュー内未読フレームをすべて破棄する
 */
esp_err_t can_dual_receive_clear_queue(can_dual_handle_t handle, can_bus_id_t bus_id);

/**
 * @brief 指定バスの受信フィルタを実行中に再設定する
 */
esp_err_t can_dual_reconfig_filter(can_dual_handle_t handle, can_bus_id_t bus_id,
                                   const can_filter_config_t *filter);

/**
 * @brief 指定バスの Bus-Off 状態からの復帰処理を開始する
 */
esp_err_t can_dual_recover(can_dual_handle_t handle, can_bus_id_t bus_id);

/**
 * @brief 指定バスの状態と送受信統計を取得する
 */
esp_err_t can_dual_get_status(can_dual_handle_t handle, can_bus_id_t bus_id,
                              can_status_t *out_status);

#ifdef __cplusplus
}
#endif
