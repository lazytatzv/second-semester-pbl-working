// Arduino Uno: ESP32-WROVER-CAM から UART で送られてくる青いボールの
// X/Y 座標・面積・放出検出フラグを受信する (env: arduino_serial) ※ RX = D0 版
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
// 受信フォーマット: "#<cx>,<cy>,<px>,<trig>\n"
//   cx   : 0..119 = ボールの重心 X 座標 [px] (カメラ90°回転補正後)、-1 = 見失い
//   cy   : 0..159 = ボールの重心 Y 座標 [px] (カメラ90°回転補正後)、-1 = 見失い
//   px   : 検出ピクセル数 (2px 間引きカウント)
//   trig : 1 = 放出検出ラッチ中 (ESP32 側で reset するまで 1)、0 = 未検出
//   旧フォーマット "#<cx>,<px>,<trig>\n" も受け付ける (cy は -1 扱い)。
#include <Arduino.h>

static constexpr uint32_t LINK_BAUD        = 9600;
static constexpr uint32_t LOST_TIMEOUT_MS  = 500;  // これ以上受信が無ければ見失い扱い

static constexpr int16_t X_MIN = 0;
static constexpr int16_t X_MAX = 119;  // 90°回転補正後の論理幅 120px - 1
static constexpr int16_t Y_MIN = 0;
static constexpr int16_t Y_MAX = 159;  // 90°回転補正後の論理高さ 160px - 1
static constexpr int32_t PX_MAX = 4800;  // 160*120/4 (2px 間引きの最大値)

// D0 = RX, D1 = TX。受信は Serial から、ログ出力も同じ Serial へ。
static char     lineBuf[24];
static uint8_t  lineLen    = 0;
static bool     inFrame    = false;
static int16_t  ballX      = -1;
static int16_t  ballY      = -1;
static bool     hasBall    = false;
static uint16_t ballPx     = 0;
static bool     releaseTrig = false;
static uint32_t lastRxMs   = 0;

// 符号付き10進数1フィールドを厳密にパースする ("-" だけや空文字は無効)
static bool parseIntField(const char* s, int32_t* out) {
  if (s == nullptr || *s == '\0') return false;
  bool neg = false;
  if (*s == '-') {
    neg = true;
    s++;
    if (*s == '\0') return false;
  }
  int32_t v = 0;
  for (; *s != '\0'; ++s) {
    if (*s < '0' || *s > '9') return false;  // 想定外の文字
    v = v * 10 + (*s - '0');
    if (v > 100000) return false;            // 桁あふれ防止
  }
  *out = neg ? -v : v;
  return true;
}

static void handleFrame() {
  lineBuf[lineLen] = '\0';
  lineLen = 0;

  // カンマ区切りで最大4フィールドに分割
  char* fields[4] = { lineBuf, nullptr, nullptr, nullptr };
  uint8_t nf = 1;
  for (char* p = lineBuf; *p != '\0'; ++p) {
    if (*p == ',') {
      *p = '\0';
      if (nf >= 4) return;  // フィールド過多は破損とみなして捨てる
      fields[nf++] = p + 1;
    }
  }

  int32_t cx = 0;
  if (!parseIntField(fields[0], &cx)) return;
  if (cx != -1 && (cx < X_MIN || cx > X_MAX)) return;  // 破損値は無視

  int32_t cy = -1;
  int32_t px = 0;
  int32_t trig = 0;

  if (nf == 4) {
    // 新フォーマット: cx, cy, px, trig
    if (!parseIntField(fields[1], &cy)) return;
    if (cy != -1 && (cy < Y_MIN || cy > Y_MAX)) return;
    if (!parseIntField(fields[2], &px) || px < 0 || px > PX_MAX) return;
    if (!parseIntField(fields[3], &trig) || (trig != 0 && trig != 1)) return;
  } else if (nf == 3) {
    // 旧フォーマット: cx, px, trig
    if (!parseIntField(fields[1], &px) || px < 0 || px > PX_MAX) return;
    if (!parseIntField(fields[2], &trig) || (trig != 0 && trig != 1)) return;
  }

  hasBall     = (cx >= 0);
  ballX       = hasBall ? static_cast<int16_t>(cx) : -1;
  ballY       = hasBall ? static_cast<int16_t>(cy) : -1;
  ballPx      = static_cast<uint16_t>(px);
  if (nf >= 3) releaseTrig = (trig == 1);  // 旧フォーマットではラッチを変更しない
  lastRxMs    = millis();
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

    if ((c >= '0' && c <= '9') || c == '-' || c == ',') {
      if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
      else { inFrame = false; lineLen = 0; }  // 長すぎる行は次の '#' まで捨てる
    } else {
      inFrame = false;  // 想定外の文字 → このフレームは捨てる
      lineLen = 0;
    }
  }

  // データが途絶えたらボールを見失った扱いにする
  // (放出検出ラッチはリンク断でも保持する。ESP32 側の reset で 0 が届く)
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
  static bool lastPrintedTrig = false;
  if (releaseTrig != lastPrintedTrig) {
    lastPrintedTrig = releaseTrig;
    Serial.print(F("trig="));
    Serial.print(releaseTrig ? 1 : 0);
    Serial.print(F(" px="));
    Serial.println(ballPx);
  }
}
