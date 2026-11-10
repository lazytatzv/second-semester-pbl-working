// Freenove ESP32-WROVER CAM カメラ単体テスト用エントリ (env: esp32_vision)
// 足回りコードとは完全に独立してビルド・書き込み・動作確認できる。
#include <Arduino.h>
#include "vision_controller.h"

static constexpr int ONBOARD_LED_PIN = 2;

static bool asciiNext = false;
static bool calNext   = false;
static bool snapNext  = false;
static bool streamLog = true;

static void printHelp() {
  Serial.println(F("Commands: red | orange | yellow | green | blue | cal | ascii | snap | stream | help"));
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
  delay(500);

  Serial.println();
  Serial.println(F("=== Freenove ESP32-WROVER CAM Vision Test (Standalone) ==="));
  Serial.printf("PSRAM: %s (%lu bytes)\n", psramFound() ? "FOUND" : "NONE", (unsigned long)ESP.getPsramSize());

  if (!vision::init()) {
    Serial.println(F("Camera init failed. Check ribbon cable and board type."));
    while (true) { delay(1000); }
  }
  Serial.println(F("Camera initialized (160x120 RGB565, NO Wi-Fi, NO PC transfer)."));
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

  static uint32_t lastPrintMs = 0;
  uint32_t nowMs = millis();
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
