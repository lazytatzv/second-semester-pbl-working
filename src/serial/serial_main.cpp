// Arduino Uno: ESP32-WROVER-CAM から UART で送られてくる青いボールの X 座標を受信する
// (env: arduino_serial)
//
// 配線:
//   ESP32 GPIO32 (TX) --> Uno D10 (RX)
//   GND              <--> GND (必ず共通接地)
//   Uno TX (D11) は未使用。5V なので ESP32 の RX にはつながない。
//
// 受信フォーマット: 1 行 1 値のテキスト
//   "0" .. "159"  ボールの重心 X 座標 [px]
//   "-1"          ボールを見失った
#include <Arduino.h>
#include <SoftwareSerial.h>

static constexpr uint8_t  LINK_RX_PIN      = 10;     // ESP32 の TX をつなぐ
static constexpr uint8_t  LINK_TX_PIN      = 11;     // 未使用
static constexpr uint32_t LINK_BAUD        = 57600;
static constexpr uint32_t LOST_TIMEOUT_MS  = 500;    // これ以上受信が無ければ見失い扱い

SoftwareSerial link(LINK_RX_PIN, LINK_TX_PIN);

static char     lineBuf[8];
static uint8_t  lineLen    = 0;
static int16_t  ballX      = -1;
static bool     hasBall    = false;
static uint32_t lastRxMs   = 0;

static void handleLine() {
  lineBuf[lineLen] = '\0';
  lineLen = 0;

  int x = atoi(lineBuf);
  hasBall  = (x >= 0);
  ballX    = hasBall ? static_cast<int16_t>(x) : -1;
  lastRxMs = millis();
}

void setup() {
  Serial.begin(115200);   // PC へのログ (USB)
  link.begin(LINK_BAUD);  // ESP32 からの受信
  Serial.println(F("Ball X receiver ready (ESP32 TX -> D10, GND-GND, 57600 baud)"));
}

void loop() {
  // 行単位で受信 (parseInt は最大 1 秒ブロックするので使わない)
  while (link.available() > 0) {
    char c = static_cast<char>(link.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (lineLen > 0) handleLine();
      continue;
    }
    if ((c >= '0' && c <= '9') || c == '-') {
      if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
      else lineLen = 0;  // 想定外に長い行は捨てる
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
