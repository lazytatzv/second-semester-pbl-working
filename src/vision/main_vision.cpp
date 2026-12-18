// Freenove ESP32-WROVER CAM カメラ単体テスト用エントリ (env: esp32_vision)
// 足回りコードとは完全に独立してビルド・書き込み・動作確認できる。
//
// 青いボールの重心 X 座標を Arduino Uno へ UART2 で送る。
//   ESP32 GPIO32 (TX) --> Uno D0 (RX)
//   GND <--> GND (必ず共通接地)
//   Uno TX は 5V なので ESP32 の RX にはつながない
#include <Arduino.h>
#include "vision_controller.h"
#include "release_detector.h"

static constexpr int ONBOARD_LED_PIN = 2;

// ---- Arduino へ座標を送る UART ----
// GPIO16/17 はモジュール内蔵 PSRAM が使用しているので使えない。
// GPIO32/33 はカメラ未使用かつ空いている。
static constexpr int      LINK_TX_PIN    = 32;
static constexpr int      LINK_RX_PIN    = 33;  // 未使用 (受信しない)
static constexpr uint32_t LINK_BAUD      = 9600;
// 送信間隔の間引きは廃止し、処理したフレームを毎回送る。
// "#119,159,4800,1\n" は最大16バイト (約16.7ms@9600bps) なので 30fps でも十分間に合う。

static HardwareSerial arduinoLink(2);  // UART2

static bool asciiNext = false;
static bool calNext   = false;
static bool snapNext  = false;
static bool streamLog = true;
static vision::ReleaseDetector releaseDetector;

static void printHelp() {
  Serial.println(F("Commands: red | orange | yellow | green | blue (default) | reset | cal | ascii | snap | stream | help"));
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
      } else if (line == "reset")  {
        releaseDetector.reset();
        Serial.println(F("[REL] manual reset -> IDLE"));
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
  uint32_t nowMs = millis();

  if (!d.ok) {
    releaseDetector.update(false, -1, -1, 0, nowMs);
    // Uno 側のタイムアウトを待たずに即座に見失いを伝える (ラッチは維持)
    arduinoLink.printf("#-1,-1,0,%d\n", releaseDetector.triggered() ? 1 : 0);
    Serial.println(F("[WARN] fb_get failed"));
    delay(50);
    return;
  }

  // 放出検出: フレームが欠けた場合も必ず not-found として渡し、
  // 欠落フレームをまたいで px 増加を数えないようにする。
  // cy は坂の下り方向の変化も見えるが、向きはカメラ設置に依存するため
  // ここでは「保持中の静止判定」にのみ使い、トリガー判定は px 増加で行う。
  vision::ReleaseState prevRel = releaseDetector.state();
  vision::ReleaseState rel = releaseDetector.update(d.found, d.cx, d.cy, d.pixels, nowMs);
  if (rel != prevRel) {
    Serial.printf("[REL] %s -> %s (cx=%d px=%lu)\n",
                  vision::releaseStateName(prevRel), vision::releaseStateName(rel),
                  d.cx, (unsigned long)d.pixels);
  }

  digitalWrite(ONBOARD_LED_PIN, d.found ? HIGH : LOW);

  // Arduino へ "#<cx>,<cy>,<px>,<trig>\n" を毎フレーム送る。
  // cx/cy=-1 は見失い、trig=1 は放出検出のラッチ (ESP32 側で reset するまで 1)。
  arduinoLink.printf("#%d,%d,%lu,%d\n",
                     d.found ? static_cast<int>(d.cx) : -1,
                     d.found ? static_cast<int>(d.cy) : -1,
                     (unsigned long)d.pixels,
                     releaseDetector.triggered() ? 1 : 0);

  // 1秒あたりの実測ループ fps (送信・ログ込み)
  static uint32_t fpsStartMs = 0;
  static uint32_t fpsFrames = 0;
  static float measuredFps = 0.0f;
  if (fpsStartMs == 0) fpsStartMs = nowMs;
  fpsFrames++;
  if (nowMs - fpsStartMs >= 1000) {
    measuredFps = fpsFrames * 1000.0f / (nowMs - fpsStartMs);
    fpsFrames = 0;
    fpsStartMs = nowMs;
  }

  static uint32_t lastPrintMs = 0;
  if (streamLog && (nowMs - lastPrintMs >= 100)) {
    lastPrintMs = nowMs;
    float totalMs = d.capMs + d.procMs;
    float instFps = (totalMs > 0.01f) ? (1000.0f / totalMs) : 0.0f;

    Serial.printf("[%s] zone=%s cx=%3d cy=%3d errX=%+5.2f px=%4lu | rel=%s trig=%d | cap=%4.1fms proc=%4.1fms (%.1f fps, loop %.1f)\n",
                  vision::getTarget().name,
                  vision::zoneName(d.zone),
                  d.cx, d.cy, d.errX,
                  (unsigned long)d.pixels,
                  vision::releaseStateName(releaseDetector.state()),
                  releaseDetector.triggered() ? 1 : 0,
                  d.capMs, d.procMs, instFps, measuredFps);
  }
}
