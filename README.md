# 2自由度×4脚 蜘蛛型ロボット

Arduino Uno + PCA9685 サーボドライバで動く 4 脚クロール歩容ロボット。
実機の寸法・サーボ負荷・課題仕様は [`docs/robot_spec.md`](docs/robot_spec.md) を参照。
配線は [`docs/wiring.md`](docs/wiring.md) を参照。
足の軌道生成と重心シフトの数理モデルは [`docs/gait_kinematics.md`](docs/gait_kinematics.md) を参照。

## 1. 書き込みとシリアル接続

ファームウェアは **足回り (`src/locomotion/`)** と **カメラ (`src/vision/`)** で分離しています。用途に応じて `-e` で環境を選んでビルド・書き込みします。

| 環境 (`-e`) | 対象ボード | 内容 |
|---|---|---|
| `uno` (デフォルト) | Arduino Uno | 足回り単体 (`src/locomotion/`) |
| `esp32_locomotion` | Freenove ESP32-WROVER CAM | 足回り単体 (`src/locomotion/`、I2C: `SDA=GPIO13`, `SCL=GPIO14`) |
| `esp32_vision` | Freenove ESP32-WROVER CAM | カメラ単体テスト (`src/vision/`、160×120 RGB565 オンチップ色検出、青ボールのX座標・放出検出をUART送信) |
| `arduino_serial` | Arduino Uno | UART受信テスト (`src/serial/`、ESP32からボールX座標・放出フラグを受信) |

```bash
# 足回り (Arduino Uno)
pio run -e uno -t upload
pio device monitor -e uno

# 足回り (ESP32-WROVER-CAM 単体)
pio run -e esp32_locomotion -t upload
pio device monitor -e esp32_locomotion

# カメラ単体テスト (ESP32-WROVER-CAM)
pio run -e esp32_vision -t upload
pio device monitor -e esp32_vision
python3 sim/cam_snap.py        # デバッグ用: スナップショットを回転補正して sim/cam_snap.png に保存 (120x160)

# 受信テスト (Arduino Uno)
pio run -e arduino_serial -t upload
pio device monitor -e arduino_serial
```

### ESP32 → Arduino の UART 通信

`esp32_vision` は起動時に **青 (BLUE)** をターゲットにし、検出したボールの重心 X 座標・面積・放出検出フラグを UART2 で毎フレーム (約 30fps) 送ります。

| ESP32-WROVER-CAM | Arduino Uno |
|---|---|
| GPIO32 (TX) | **D0 (RX)** |
| GND | GND (必ず共通) |
| GPIO33 (RX) | つながない (Uno の TX は 5V) |

- ボーレート: **9600**(モニタも `9600` で開く)
- フォーマット: `#<cx>,<cy>,<px>,<trig>\n`
  - `cx`: `"0"`〜`"119"` = 重心 X [px] (カメラ90°回転補正後の左右方向。論理画像は 120×160)、`"-1"` = 見失い
  - `cy`: `"0"`〜`"159"` = 重心 Y [px] (カメラ90°回転補正後の上下方向)、`"-1"` = 見失い
  - `px`: 検出ピクセル数 (2px 間引きカウント)。`cx=-1` のときも生の値を送る
  - `trig`: `"1"` = 放出検出ラッチ中、`"0"` = 未検出。ESP32 側で `reset` するまで `1` のまま
  - 旧フォーマット `#<cx>,<px>,<trig>\n` も Uno 側は受け付けます (`cy=-1` 扱い)
- ピン・ボーレートは `src/vision/main_vision.cpp` と `src/serial/serial_main.cpp` の定数で変更できます。
- カメラの取り付け角は `src/vision/vision_controller.cpp` の `CAMERA_ROTATION_DEG` (デフォルト `90`: 画像を時計回りに90°回して正立) で補正します。左右が逆になる場合は `270` に変更してください (`sim/cam_snap.py --rotation` も合わせる)。

### 放出検出 (誤検出対策)

TA がボールを持って動かしている間は青いボールが写り続けるため、単純な「青が見えたら開始」では誤作動します。`include/release_detector.h` の状態機械で、保持中と放出を区別します。

| 状態 | 意味・遷移条件 |
|---|---|
| `IDLE` | ボール未検出。検出したら `READY` へ |
| `READY` | ボールの `cx`/`cy`/`px` が 400ms 連続で安定 (静止保持) したら `ARMED` へ。動きがあれば安定タイマーをやり直す |
| `ARMED` | `px` の増加 (接近による面積増加) が 3 フレーム連続し、合計増加が 6px かつ 6% 以上なら `TRIGGERED` へ |
| `TRIGGERED` | ラッチ。ESP32 の USB シリアルに `reset` を送るまで解除しない |

- ボールを見失ったフレームや `fb_get` 失敗フレームでは追跡をリセットし、欠落フレームをまたいで `px` 増加を数えません。
- 調整値は `ReleaseConfig` (`include/release_detector.h`) にまとめています。
- 放出検出ラッチの解除は `esp32_vision` の USB シリアル (115200) で `reset` コマンドを送ります。

### 30fps 化について

QQVGA RGB565 では `esp32-camera` の DMA イベントキューが 1 個しかなく、VSYNC/EOF が重なると約 0.9 秒ごとに 2 フレーム (~100ms) 落ちていました。`src/vision/cam_hal_patch.c` (上流 `driver/cam_hal.c` を取り込んだもの) でキュー長を 8 に拡大し、30fps を安定維持しています。また `vision_controller.cpp` で XCLK=24MHz、`CLKRC=0x01` に設定して 30fps を出しています。

> **D0 を使う場合の注意**
> - D0/D1 は USB シリアルと共有。**書き込み中は ESP32 の TX 線を D0 から外す**(つないだままだとアップロードに失敗する)
> - モニタは見るだけにする(PC から文字を送ると ESP32 のデータと衝突する)

> **Arduino IDE のシリアルモニタを使う場合**
> - ボーレートを環境に合わせる (`uno` / `esp32_locomotion` は **115200 baud**、`arduino_serial` は **9600 baud**)
> - 改行コードを **「改行のみ (LF)」または「CRおよびLF」** にする（「改行なし」だとコマンドが実行されません）
> - サーボ電源（5〜6V）は USB とは別系統で給電すること

## 2. シリアルコマンド一覧

1 行ずつ入力して Enter で送信します（大文字・小文字は区別しません）。

| コマンド | 動作 |
|---|---|
| `check` | サーボの動作確認（FL → FR → RL → RR の順に 1 本ずつ上げて前後に振る） |
| `stand` / `stop` | 歩行を止めて待機姿勢に戻る |
| `start` | 現在の `speed` / `turn` で歩行開始 |
| `fwd` | 前進（`speed = 1.0`, `turn = 0.0`） |
| `back` | 後退（`speed = -1.0`, `turn = 0.0`） |
| `left` | 左旋回（現在の `speed` のまま `turn = -0.8`） |
| `right` | 右旋回（現在の `speed` のまま `turn = +0.8`） |
| `speed <-1..1>` | 前後速度を細かく指定（例: `speed 0.5`, `speed -0.4`） |
| `turn <-1..1>` | 旋回量を細かく指定（例: `turn -0.3` で緩やかに左、`-1`〜`+1`） |
| `status` | 現在の状態を表示（`WALK/STANDBY`, `speed`, `turn`, `phase`） |
| `help` / `?` | コマンド一覧を表示 |

### 初回チェックと調整

1. `check` を実行し、表示される脚名（`Leg FL` など）と同じ脚が「上がる → 前に振る → 後ろに振る → 戻る」の順に動くか確認する。
2. 逆向きに動く軸があれば [`include/config.h`](include/config.h) の `LEGS` 表の `yawDir` / `kneeDir`（`+1` / `-1`）を反転する。
3. `stand` で立たせたとき角度がずれている脚は、`LEGS` 表の `yawTrim` / `kneeTrim` [deg] で微調整する。

## 3. シミュレータ (`sim/`)

| ツール | 実行方法 | 内容 |
|---|---|---|
| ブラウザ版シミュレータ | `sim/robot_sim.html` をブラウザで開く | スライダーで歩容パラメータを調整し、俯瞰・正面・軌跡をリアルタイム表示 |
| 安定余裕の解析 | `python3 sim/run_analysis.py` | 3 脚支持率と安定余裕（最小・平均 [mm]）を計算 |
| 機体座標の軌道図 | `python3 sim/gait_sim.py` | `sim/gait.png`, `sim/gait.gif` を出力 |
| ワールド座標の歩行図 | `python3 sim/world_sim.py` | `sim/world.png`, `sim/world.gif` を出力 |
