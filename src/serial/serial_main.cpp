// Arduino Uno: ESP32-WROVER-CAM から UART で送られてくる青いボールの X 座標を受信する
// (env: arduino_serial)  ※ RX = D0 (ハードウェア UART0) 版
//
// 配線:
//   ESP32 GPIO32 (TX) --> Uno D0 (RX)
//   GND              <--> GND (必ず共通接地)
//   Uno D1 (TX) は USB へのログ出力に使う。ESP32 の RX にはつながない。
//
// 注意:
//   D0/D1 は USB シリアル (ATmega16U2) と共有している。
//   - 書き込み(アップロード)中は ESP32 の TX 線を D0 から外すこと。
//     つないだままだと ESP32 の信号が avrdude の通信と衝突して失敗する。
//   - モニタは「見るだけ」にする。PC から文字を送ると ESP32 のデータと衝突する。
//   - モニタのボーレートは 9600 に合わせる (Uno の Serial が 9600 のため)。
//
// 受信フォーマット: "#<値>\n"
//   "#0" .. "#159"  ボールの重心 X 座標 [px]
//   "#-1"           ボールを見失った
#include <Arduino.h>

static constexpr uint32_t LINK_BAUD        = 9600;
static constexpr uint32_t LOST_TIMEOUT_MS  = 500;  // これ以上受信が無ければ見失い扱い

static constexpr int16_t X_MIN = 0;
static constexpr int16_t X_MAX = 159;  // QQVGA の幅 - 1

// D0 = RX, D1 = TX。受信は Serial から、ログ出力も同じ Serial へ。
static char     lineBuf[6];
static uint8_t  lineLen    = 0;
static bool     inFrame    = false;
static int16_t  ballX      = -1;
static bool     hasBall    = false;
static uint32_t lastRxMs   = 0;

static void handleFrame() {
  lineBuf[lineLen] = '\0';
  lineLen = 0;

  // "-" だけ等の壊れた値は捨てる
  if (lineBuf[0] == '-' && lineBuf[1] == '\0') return;

  int x = atoi(lineBuf);
  if (x != -1 && (x < X_MIN || x > X_MAX)) return;  // 破損値は無視

  hasBall  = (x >= 0);
  ballX    = hasBall ? static_cast<int16_t>(x) : -1;
  lastRxMs = millis();
}

void setup() {
  // ハードウェア UART0: RX=D0 (ESP32から), TX=D1 (PCへログ)
  Serial.begin(LINK_BAUD);
  Serial.println(F("Ball X receiver ready (ESP32 TX -> D0, GND-GND, 9600 baud)"));
}

void loop() {
  // 行単位で受信。"#" でフレームを再同期するので、途中で文字が化けても復帰する。
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    if (c == '#') {  // フレーム開始
      inFrame = true;
      lineLen = 0;
      continue;
    }
    if (c == '\n') {
      if (inFrame && lineLen > 0) handleFrame();
      inFrame = false;
      lineLen = 0;
      continue;
    }
    if (!inFrame) continue;  // フレーム外の文字は無視

    if ((c >= '0' && c <= '9') || c == '-') {
      if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
      else { inFrame = false; lineLen = 0; }  // 長すぎる行は次の '#' まで捨てる
    } else {
      inFrame = false;  // 想定外の文字 → このフレームは捨てる
      lineLen = 0;
    }
  }

  // データが途絶えたらボールを見失った扱いにする
  if (hasBall && (millis() - lastRxMs > LOST_TIMEOUT_MS)) {
    hasBall = false;
    ballX = -1;
  }

  // 値が変わったときだけログ出力 (毎フレームだと表示が流れすぎるため)
  static int16_t lastPrintedX = -2;
  if (ballX != lastPrintedX) {
    lastPrintedX = ballX;
    Serial.print(F("ballX="));
    Serial.println(ballX);
  }
}
