# espidf_CAN_library

ESP-IDF（新 TWAI ドライバ `esp_driver_twai`）向けの Classic CAN（標準 11bit ID 専用・リアルタイム即配信）ライブラリです。
送信側 ESP32 向けの `CAN_send` と、受信側 ESP32 向けの `CAN_receive` の 2 つの独立コンポーネントで構成されています。

## 主な特徴

- **標準 11bit ID 専用**（`0x000` 〜 `0x7FF`、最大 8 バイト）。拡張 29bit ID は使用しません（送信時はエラー返却、受信時は必ず除外）。
- **リアルタイム・待機なし（非ブロッキング）設計**:
  - 送信・受信 API はすべてタイムアウト待ちなし（`0 ms`）で即座に返却。
  - `CAN_send` はデフォルトでシングルショット（`fail_retry_cnt = 0`）設定のため、相手不在時でもリトライで詰まらず、古いデータがキューに溜まりません。
  - `CAN_receive` はデフォルトでキュー満杯時に最古フレームを破棄して最新フレームを保持します（`overwrite_on_full = true`）。
- **`CAN_send`**:
  - 単一フレーム即送信（`can_send_frame` / `can_send_data`）
  - **複数 ID への一括即送信**（`can_send_multi` — 各 ID ごとに異なるデータ・データ長を配列で渡してまとめて即投入）
  - 内部送信スロットプール（ISR で自動返却）により、呼び出し元バッファのライフタイムを気にせず安全に送信可能
- **`CAN_receive`**:
  - **全標準 ID / 単一 ID（マスク対応）/ Dual ID（マスク対応）** フィルタをサポート
  - 内部 FreeRTOS キュー方式（`can_receive_read`）により、通常タスク内から待機なしで安全に取得可能
  - 実行中のフィルタ再設定（`can_receive_reconfig_filter`）に対応

---

## コンポーネント構成

```text
components/
├── CAN_send/       # 送信側コンポーネント（単体利用可能）
└── CAN_receive/    # 受信側コンポーネント（単体利用可能）
```

依存コンポーネント: `esp_driver_twai`（ESP-IDF v5.5 / v6.x 以降）

---

## 使い方

### 1. 送信側（`CAN_send`）

```c
#include "CAN_send.h"

can_send_config_t cfg = CAN_SEND_CONFIG_DEFAULT(GPIO_NUM_4, GPIO_NUM_5, 500000);
can_send_handle_t tx = NULL;
ESP_ERROR_CHECK(can_send_init(&cfg, &tx));

// 複数 ID にそれぞれ別データをまとめて即送信（待機なし）
can_send_frame_t frames[] = {
    { .id = 0x101, .data = { 0x01, 0x02, 0x03, 0x04 }, .len = 4 },
    { .id = 0x102, .data = { 0xAA, 0xBB },             .len = 2 },
    { .id = 0x200, .data = { 0xFF },                   .len = 1 },
};
can_send_multi(tx, frames, 3);

// 単一フレーム即送信（簡易関数）
uint8_t payload[2] = { 0x12, 0x34 };
can_send_data(tx, 0x101, payload, sizeof(payload));
```

※ 1 回で送るフレーム数がデフォルトの `16` 件を超える場合は、`cfg.tx_queue_depth` を送信件数以上に増やしてください。

### 2. 受信側（`CAN_receive`）

```c
#include "CAN_receive.h"

can_receive_config_t cfg = CAN_RECEIVE_CONFIG_DEFAULT(GPIO_NUM_4, GPIO_NUM_5, 500000);

// フィルタ選択（いずれか1つを指定）
// 1) 全標準ID受信（デフォルト）
// cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_ACCEPT_ALL();
// 2) 単一ID 完全一致
// cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_SINGLE_ID(0x101);
// 3) Dual ID 完全一致（2つの標準IDを受信）
cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_DUAL_ID(0x101, 0x200);
// 4) Dual ID マスク指定（1=一致必須, 0=任意）
// cfg.filter = (can_receive_filter_config_t)CAN_RECEIVE_FILTER_CONFIG_DUAL_MASK(0x100, 0x7F0, 0x200, 0x7FF);

can_receive_handle_t rx = NULL;
ESP_ERROR_CHECK(can_receive_init(&cfg, &rx));

// 届いているフレームを待機なしで取り出す（空なら ESP_ERR_NOT_FOUND を即返却）
can_receive_frame_t frame = {0};
while (can_receive_read(rx, &frame) == ESP_OK) {
    // frame.id (0x000〜0x7FF), frame.len (0〜8), frame.data[0..7]
}
```

> **注意**: 送信側と受信側の 2 台構成で CAN 通信する場合、受信側が ACK を返す必要があるため `listen_only` はデフォルトの `false` のまま使用し、TX/RX 両ピンを CAN トランシーバに接続してください。
