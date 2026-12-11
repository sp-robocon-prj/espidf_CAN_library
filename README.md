# espidf_CAN_library

ESP-IDF（新 TWAI ドライバ `esp_driver_twai`）向けの **送受信統合 Classic CAN（標準 11bit ID 専用・リアルタイム即配信）** ライブラリです。
1 つのコンポーネント（`CAN.h`）・1 つのハンドル（`can_handle_t`）で、**送信専用・受信専用・送受信両用（全二重）** のどの基板にも対応します。

## 主な特徴

- **1 コンポーネント・1 ヘッダ統合 (`#include "CAN.h"`)**:
  - 同一 ESP32 上で `can_send_*()` と `can_receive_wait()` を同時に使用可能（ハードウェア TWAI ノードを共有）。
  - リポジトリ直下に `CMakeLists.txt` / `CAN.c` / `include/CAN.h` を配置しているため、`idf_component.yml` での `path:` 指定は不要です（動作確認用プロジェクトは `examples/basic/` に配置）。
- **標準 11bit ID 専用**（`0x000` 〜 `0x7FF`、最大 8 バイト）。拡張 29bit ID は使用しません（送信時はエラー返却、受信時は必ず除外）。
- **リアルタイム設計**:
  - 全送信 API はタイムアウト待ちなし（`0 ms`）で即返却。
  - 受信 API（`can_receive_wait`）は待機時間指定に対応し、`CAN_WAIT_FOREVER` で受信即起床のイベント駆動、`0` で非ブロッキング即取り出しが可能。
  - デフォルトで自動リトライ（`fail_retry_cnt = -1`）設定。複数台同時送信でアービトレーション負けしてもハードウェアが自動再送します（相手不在時のキュー溜まりを抑えたい場合は `cfg.fail_retry_cnt = 0` や `3`〜`5` に変更可能）。
  - 受信キュー満杯時は最古フレームを破棄して最新フレームを保持（`overwrite_on_full = true`）。
- **送信機能**:
  - 単一フレーム即送信（`can_send_frame` / `can_send_data` / `can_send_struct`）
  - **複数 ID への一括即送信**（`can_send_multi` + `can_frame_from_struct` — 事前検証により空き不足時は部分送信せず即 `ESP_ERR_TIMEOUT`）
- **受信機能**:
  - **全標準 ID / 単一 ID（マスク対応）/ Dual ID（マスク対応）/ 受信無効** フィルタをサポート
  - 内部 FreeRTOS キュー方式（`can_receive_wait` / `can_receive_struct_wait`）で通常タスクから安全にイベント駆動／非ブロッキング取得が可能
  - `can_frame_unpack` により受信フレームから構造体へサイズ検証付きで直接展開可能
  - 実行中のフィルタ再設定（`can_reconfig_filter`）に対応
- **struct ペイロード管理（8バイト以内）**:
  - `CAN_PACKED`（パディング抑止）と `CAN_STATIC_ASSERT_PAYLOAD` により、8バイト超過をコンパイル時に検出
  - `can_send_struct` / `can_frame_from_struct` / `can_frame_pack` / `can_frame_unpack` / `can_receive_struct_wait` すべてがコンパイル時にサイズ上限（8バイト）を自動チェック
- **Dual CAN 対応（CAN トランシーバー 2 系統同時利用）**:
  - ESP32-C6 / ESP32-C5 / ESP32-P4 / ESP32-S31 など複数 TWAI コントローラ搭載チップで 2 系統を同時制御（`#include "CAN.h"` のまま利用可能）
  - バスごとに独立したボーレート・受信フィルタ・送受信キューを保持（例: CAN0 = 1 Mbps モータ系 / CAN1 = 500 kbps センサ系）
  - `can_dual_receive_wait()` により **1 つの受信タスクで CAN0 / CAN1 の両方をイベント駆動待機**（ラウンドロビン取得で片系高負荷時の飢餓を防止）
  - 初期化時の GPIO ピン衝突検出・失敗時ロールバック解放・バス間転送ヘルパー（`can_dual_forward()`）を搭載

---

## 導入方法（`idf_component.yml`）

```yaml
dependencies:
  espidf_CAN_library:
    git: https://github.com/sp-robocon-prj/espidf_CAN_library.git
    version: "v1.2.0"
```

依存コンポーネント: `esp_driver_twai`（ESP-IDF v5.5 / v6.x 以降）

---

## 使い方

### 1. 送受信両用（メイン基板・サブ基板共通）

```c
#include "CAN.h"

can_config_t cfg = CAN_CONFIG_DEFAULT(GPIO_NUM_5, GPIO_NUM_4, 500000);

// 受信フィルタを選択（用途に合わせて1つ指定）
// 1) 全標準ID受信（デフォルト）
// cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_ACCEPT_ALL();
// 2) 単一ID 完全一致
// cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_SINGLE_ID(0x101);
// 3) Dual ID 完全一致（2つの標準IDを受信）
cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_DUAL_ID(0x101, 0x200);
// 4) Dual ID マスク指定（1=一致必須, 0=任意）
// cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_DUAL_MASK(0x100, 0x7F0, 0x200, 0x7FF);
// 5) 送信専用（RX 割り込みを止める）
// cfg.filter = (can_filter_config_t)CAN_FILTER_CONFIG_NONE();

// デフォルトは fail_retry_cnt = -1（複数台同時送信時の自動リトライ有効・非ブロッキング）
// 相手未接続時に送信キューを溜めたくない場合は 0（シングルショット）や 3〜5 に変更可能
// cfg.fail_retry_cnt = 0;

can_handle_t can = NULL;
ESP_ERROR_CHECK(can_init(&cfg, &can));

// 複数 ID にそれぞれ別データをまとめて即送信（待機なし）
can_frame_t tx_frames[] = {
    { .id = 0x101, .data = { 0x01, 0x02, 0x03, 0x04 }, .len = 4 },
    { .id = 0x102, .data = { 0xAA, 0xBB },             .len = 2 },
    { .id = 0x200, .data = { 0xFF },                   .len = 1 },
};
can_send_multi(can, tx_frames, 3);

// 単一フレーム即送信（簡易関数）
uint8_t payload[2] = { 0x12, 0x34 };
can_send_data(can, 0x101, payload, sizeof(payload));

// 受信専用タスクでイベント駆動受信（フレーム到着までスリープ待機し、届いたら即起床）
can_frame_t rx_frame = {0};
if (can_receive_wait(can, &rx_frame, CAN_WAIT_FOREVER) == ESP_OK) {
    // rx_frame.id (0x000〜0x7FF), rx_frame.len (0〜8), rx_frame.data[0..7]
}

// ※ 周期ループ内で待たずに取り出したい場合は timeout_ms = 0 を指定
// for (int i = 0; i < 32 && can_receive_wait(can, &rx_frame, 0) == ESP_OK; i++) { ... }
```

### 2. `struct` でのデータ管理（8バイト以内・推奨）

`data[8]` に 1 バイトずつ詰める代わりに、任意の `CAN_PACKED` 構造体（最大 8 バイト）をそのまま送受信できます。8 バイトを超える構造体を渡した場合はコンパイルエラーになります。

複数プロジェクト（メイン基板・サブ基板など）で CAN 通信する場合は、サンプルの `examples/basic/main/can_messages.h` のように **ID と構造体定義を別ヘッダ（`.h`）に切り出して共通化** しておくと、基板間のデータ形式の食い違いを防げます。

**`can_messages.h`（各プロジェクトで共有する定義ヘッダ）:**

```c
#pragma once
#include <stdint.h>
#include "CAN.h"

#define CAN_ID_MOTOR_A    0x101U
#define CAN_ID_SENSOR_CMD 0x200U

// パディング無しで構造体を定義（8バイト以下）
typedef struct CAN_PACKED {
    uint8_t seq;
    int16_t target_rpm;
    uint8_t mode;
} motor_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(motor_cmd_t);

typedef struct CAN_PACKED {
    uint8_t command;
    uint8_t seq;
} sensor_cmd_t;
CAN_STATIC_ASSERT_PAYLOAD(sensor_cmd_t);
```

**`main.c`（送受信側での利用例）:**

```c
#include "CAN.h"
#include "can_messages.h"

// 1) 単一 struct を即送信
motor_cmd_t motor = { .seq = 1, .target_rpm = 1500, .mode = 1 };
can_send_struct(can, CAN_ID_MOTOR_A, &motor);

// 2) 複数 ID の struct をまとめて一括即送信
sensor_cmd_t sensor = { .command = 0x01, .seq = 1 };
can_frame_t batch[] = {
    can_frame_from_struct(CAN_ID_MOTOR_A, &motor),
    can_frame_from_struct(CAN_ID_SENSOR_CMD, &sensor),
};
can_send_multi(can, batch, sizeof(batch) / sizeof(batch[0]));

// 3) 複数 ID を受信して ID ごとに struct へ展開（サイズ一致を自動検証）
can_frame_t rx_frame = {0};
if (can_receive_wait(can, &rx_frame, CAN_WAIT_FOREVER) == ESP_OK) {
    switch (rx_frame.id) {
    case CAN_ID_MOTOR_A: {
        motor_cmd_t rx_motor = {0};
        if (can_frame_unpack(&rx_frame, &rx_motor) == ESP_OK) {
            // rx_motor.target_rpm などをそのまま参照可能
        }
        break;
    }
    case CAN_ID_SENSOR_CMD: {
        sensor_cmd_t rx_sensor = {0};
        if (can_frame_unpack(&rx_frame, &rx_sensor) == ESP_OK) {
            // rx_sensor.command などをそのまま参照可能
        }
        break;
    }
    }
}

// 4) 単一フォーマットのみ受信する場合は1回で待機＋展開も可能（第2引数 out_id は NULL 可）
motor_cmd_t rx_motor = {0};
uint16_t rx_id = 0;
if (can_receive_struct_wait(can, &rx_id, &rx_motor, CAN_WAIT_FOREVER) == ESP_OK) {
    // rx_id と rx_motor を取得完了
}
```

> **struct 送受信の注意点**
> - ESP32 同士（いずれもリトルエンディアン）であれば `CAN_PACKED` 構造体をそのまま共有できます。ビッグエンディアンのマイコンと通信する場合はバイトオーダー変換を行ってください。
> - `can_frame_unpack()` / `can_receive_struct_wait()` は受信データ長（`len`）と `sizeof(struct)` が一致しない場合に `ESP_ERR_INVALID_SIZE` を返します。

### 3. Dual CAN（CAN トランシーバー 2 系統同時利用）

ESP32-C6 などハードウェア TWAI コントローラを 2 基以上搭載するターゲットでは、1 枚のマイコンに 2 つの CAN トランシーバーを接続して独立運用できます（サンプルは `examples/dual_can/` を参照）。

| ハードウェア TWAI 数 (`CAN_MAX_CONTROLLERS`) | 対象ターゲット | `CAN_DUAL_SUPPORTED` |
| :--- | :--- | :--- |
| **2 基** | ESP32-C6, ESP32-C5, ESP32-S31 | `1`（対応） |
| **3 基** | ESP32-P4 | `1`（対応・最大 3 系統） |
| **1 基** | ESP32, ESP32-S2, ESP32-S3, ESP32-C3, ESP32-H2, ESP32-H21, ESP32-H4 | `0`（非対応・`can_dual_init()` は `ESP_ERR_NOT_SUPPORTED`） |

```c
#include "CAN.h"

// CAN_BUS_0: TX=GPIO21, RX=GPIO20, 1 Mbps（例: モータ系統）
// CAN_BUS_1: TX=GPIO5,  RX=GPIO4,  500 kbps（例: センサ系統）
can_dual_config_t cfg = CAN_DUAL_CONFIG_DEFAULT(
    GPIO_NUM_21, GPIO_NUM_20, 1000000,
    GPIO_NUM_5,  GPIO_NUM_4,  500000
);

// 各バスに個別の受信フィルタを設定可能
cfg.bus[CAN_BUS_0].filter = (can_filter_config_t)CAN_FILTER_CONFIG_SINGLE_ID(0x181);
cfg.bus[CAN_BUS_1].filter = (can_filter_config_t)CAN_FILTER_CONFIG_ACCEPT_ALL();

can_dual_handle_t dual = NULL;
ESP_ERROR_CHECK(can_dual_init(&cfg, &dual));

// バスを指定して struct を即送信
can_dual_send_struct(dual, CAN_BUS_0, 0x101, &motor_cmd);
can_dual_send_struct(dual, CAN_BUS_1, 0x201, &sensor_cmd);

// 1 つの受信タスクで CAN_BUS_0 / CAN_BUS_1 の両方からイベント駆動受信
can_bus_id_t bus = CAN_BUS_0;
can_frame_t rx_frame = {0};
if (can_dual_receive_wait(dual, &bus, &rx_frame, CAN_WAIT_FOREVER) == ESP_OK) {
    if (bus == CAN_BUS_0) {
        // CAN0 からのフレーム処理（必要なら CAN1 へブリッジ転送も可能）
        // can_dual_forward(dual, CAN_BUS_1, &rx_frame);
    } else {
        // CAN1 からのフレーム処理
    }
}

// 既存の個別 API を使いたい場合は can_dual_get_bus() で can_handle_t を取得可能
can_handle_t bus0 = can_dual_get_bus(dual, CAN_BUS_0);
```

> **Dual CAN の注意点**
> - CAN0 と CAN1 で GPIO ピンが重複している場合、`can_dual_init()` は `ESP_ERR_INVALID_ARG` を返して初期化を中断します。ストラッピングピン（ESP32-C6 の GPIO8 / 9 / 15 等）や USB-JTAG ピン（GPIO12 / 13）は避けてください。
> - `can_dual_init()` で作成したハンドルを解放するときは、個別の `can_deinit()` ではなく必ず `can_dual_deinit()` を呼び出してください。
> - `examples/dual_can/main/main.c` の `APP_MODE` を `1` に設定し、2 つのトランシーバーの CANH-CANH / CANL-CANL 同士を接続（終端抵抗あり）すると、ESP32-C6 単体で双方向疎通テストができます。

> **運用の注意点**
> - 高速な受信ループ（10 ms 周期など）の中で毎フレーム `ESP_LOGI` / `printf` を出力すると UART0（115200 bps）が詰まって Watchdog が発動する原因になります。ログは間引いて出力してください。
> - 1 回で送るフレーム数がデフォルトの `16` 件を超える場合は、`cfg.tx_queue_depth` を送信件数以上に増やしてください。
> - デフォルトの `fail_retry_cnt = -1` では送信関数自体は非ブロッキングで即返却されますが、受信側（ACK を返す基板）が 1 台も接続されていない間は先頭フレームを再送し続けて送信キューが満杯（`ESP_ERR_TIMEOUT`）になります。相手未接続時のキュー溜まりを避けたい場合は `cfg.fail_retry_cnt = 0`（シングルショット）または `3`〜`5`（回数制限）に変更してください。
