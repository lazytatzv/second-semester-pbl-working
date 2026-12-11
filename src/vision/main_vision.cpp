// Freenove ESP32-WROVER CAM カメラ単体テスト用エントリ (env: esp32_vision)
// 足回りコードとは完全に独立してビルド・書き込み・動作確認できる。
//
// 青いボールの重心 X 座標を Arduino Uno へ UART2 で送る。
//   ESP32 GPIO32 (TX) --> Uno D10 (RX)
//   GND <--> GND (必ず共通接地)
//   Uno TX は 5V なので ESP32 の RX にはつながない
#include <Arduino.h>
#include "vision_controller.h"

static constexpr int ONBOARD_LED_PIN = 2;

// ---- Arduino へ座標を送る UART ----
// GPIO16/17 はモジュール内蔵 PSRAM が使用しているので使えない。
// GPIO32/33 はカメラ未使用かつ空いている。
static constexpr int      LINK_TX_PIN    = 32;
static constexpr int      LINK_RX_PIN    = 33;  // 未使用 (受信しない)
static constexpr uint32_t LINK_BAUD      = 9600;
static constexpr uint32_t SEND_INTERVAL_MS = 50;  // 20 Hz (SoftwareSerial の負荷を抑える)

static HardwareSerial arduinoLink(2);  // UART2

static bool asciiNext = false;
static bool calNext   = false;
static bool snapNext  = false;
static bool streamLog = true;

static void printHelp() {
  Serial.println(F("Commands: red | orange | yellow | green | blue (default) | cal | ascii | snap | stream | help"));
}

static void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c != '\n') {
      if (line.length() < 32) line += c;
      continue;
    }
    line.trim();
    line.toLowerCase();
    if (line.length() > 0) {
      if (vision::setPreset(line.c_str())) {
        Serial.printf("[MODE] %s\n", vision::getTarget().name);
      } else if (line == "cal")    { calNext = true; }
      else if (line == "ascii")    { asciiNext = true; }
      else if (line == "snap")     { snapNext = true; }
      else if (line == "stream")   { streamLog = !streamLog; Serial.printf("[STREAM] %s\n", streamLog ? "ON" : "OFF"); }
      else                         { printHelp(); }
    }
    line = "";
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ONBOARD_LED_PIN, OUTPUT);
  digitalWrite(ONBOARD_LED_PIN, LOW);

  arduinoLink.begin(LINK_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);

  delay(500);

  Serial.println();
  Serial.println(F("=== Freenove ESP32-WROVER CAM Vision Test (Standalone) ==="));
  Serial.printf("PSRAM: %s (%lu bytes)\n", psramFound() ? "FOUND" : "NONE", (unsigned long)ESP.getPsramSize());

  if (!vision::init()) {
    Serial.println(F("Camera init failed. Check ribbon cable and board type."));
    while (true) { delay(1000); }
  }
  vision::setPreset("blue");
  Serial.printf("Camera initialized (160x120 RGB565). Target=%s\n", vision::getTarget().name);
  Serial.printf("UART2 -> Arduino: TX=GPIO%d RX=GPIO%d %lu baud\n",
                LINK_TX_PIN, LINK_RX_PIN, (unsigned long)LINK_BAUD);
  printHelp();
}

void loop() {
  handleSerial();

  vision::Detection d = vision::step(calNext, asciiNext, snapNext);
  calNext = asciiNext = snapNext = false;

  if (!d.ok) {
    Serial.println(F("[WARN] fb_get failed"));
    delay(50);
    return;
  }

  digitalWrite(ONBOARD_LED_PIN, d.found ? HIGH : LOW);

  // Arduino へ重心 X 座標を "#<cx>\n" で送る。見失ったフレームは "#-1"。
  static uint32_t lastSendMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = nowMs;
    arduinoLink.printf("#%d\n", d.found ? static_cast<int>(d.cx) : -1);
  }

  static uint32_t lastPrintMs = 0;
  if (streamLog && (nowMs - lastPrintMs >= 100)) {
    lastPrintMs = nowMs;
    float totalMs = d.capMs + d.procMs;
    float fps = (totalMs > 0.01f) ? (1000.0f / totalMs) : 0.0f;

    Serial.printf("[%s] zone=%s cx=%3d cy=%3d errX=%+5.2f px=%4lu | cap=%4.1fms proc=%4.1fms (%.1f fps)\n",
                  vision::getTarget().name,
                  vision::zoneName(d.zone),
                  d.cx, d.cy, d.errX,
                  (unsigned long)d.pixels,
                  d.capMs, d.procMs, fps);
  }
}
