#include "vision_controller.h"
#include <math.h>
#include <strings.h>
#include "esp_camera.h"

namespace vision {

// =============================================================================
// Freenove ESP32-WROVER CAM (CAMERA_MODEL_WROVER_KIT) ピン定義
// =============================================================================
static constexpr int PWDN_GPIO_NUM  = -1;
static constexpr int RESET_GPIO_NUM = -1;
static constexpr int XCLK_GPIO_NUM  = 21;
static constexpr int SIOD_GPIO_NUM  = 26;
static constexpr int SIOC_GPIO_NUM  = 27;

static constexpr int Y9_GPIO_NUM    = 35;
static constexpr int Y8_GPIO_NUM    = 34;
static constexpr int Y7_GPIO_NUM    = 39;
static constexpr int Y6_GPIO_NUM    = 36;
static constexpr int Y5_GPIO_NUM    = 19;
static constexpr int Y4_GPIO_NUM    = 18;
static constexpr int Y3_GPIO_NUM    =  5;
static constexpr int Y2_GPIO_NUM    =  4;
static constexpr int VSYNC_GPIO_NUM = 25;
static constexpr int HREF_GPIO_NUM  = 23;
static constexpr int PCLK_GPIO_NUM  = 22;

static constexpr uint32_t MIN_BLOB_PIXELS = 40;  // ノイズ除去用の最小面積 [px]
static constexpr uint32_t CAM_XCLK_HZ = 24000000;  // 20MHz→24MHzで読み出し高速化 (不安定なら20000000に戻す)

// カメラの取り付け回転 (raw 画像を時計回りに何度回すと正立するか)。
// 90/270 のとき論理画像は 120x160 になり、cx の範囲は 0..119 になる。
// 左右が逆に表示される場合は 90 <-> 270 を入れ替える。
static constexpr int CAMERA_ROTATION_DEG = 90;
static_assert(CAMERA_ROTATION_DEG == 0 || CAMERA_ROTATION_DEG == 90 ||
              CAMERA_ROTATION_DEG == 180 || CAMERA_ROTATION_DEG == 270,
              "CAMERA_ROTATION_DEG must be 0, 90, 180, or 270");

static const ColorTarget PRESETS[] = {
  { "RED",    342,  18, 95, 50 },
  { "ORANGE",  12,  36, 95, 60 },
  { "YELLOW",  36,  68, 85, 65 },
  { "GREEN",   75, 155, 70, 45 },
  { "BLUE",   190, 250, 80, 45 },
};

static ColorTarget target = PRESETS[4];  // 起動時は青 (BLUE)

// =============================================================================
// 高速整数 RGB565 (Big-Endian) -> HSV 変換
// =============================================================================
static inline void rgb565ToHsv(uint16_t p, int16_t& H, uint8_t& S, uint8_t& V) {
  uint8_t r5 = (p >> 11) & 0x1F;
  uint8_t g6 = (p >> 5) & 0x3F;
  uint8_t b5 = p & 0x1F;
  int r = (r5 << 3) | (r5 >> 2);
  int g = (g6 << 2) | (g6 >> 4);
  int b = (b5 << 3) | (b5 >> 2);

  int cmax = max(r, max(g, b));
  int cmin = min(r, min(g, b));
  int delta = cmax - cmin;

  V = static_cast<uint8_t>(cmax);
  if (cmax == 0 || delta == 0) {
    S = 0;
    H = 0;
    return;
  }

  S = static_cast<uint8_t>((delta * 255) / cmax);
  int h;
  if (cmax == r) {
    h = (60 * (g - b)) / delta;
    if (h < 0) h += 360;
  } else if (cmax == g) {
    h = 120 + (60 * (b - r)) / delta;
  } else {
    h = 240 + (60 * (r - g)) / delta;
  }
  H = static_cast<int16_t>(h);
}

static inline bool isTargetPixel(int16_t H, uint8_t S, uint8_t V) {
  if (S < target.sMin || V < target.vMin) return false;
  if (target.hMin <= target.hMax) {
    return (H >= target.hMin && H <= target.hMax);
  }
  return (H >= target.hMin || H <= target.hMax);
}

static void calibrateCenterRegion(const camera_fb_t* fb) {
  const int w = fb->width;
  const int h = fb->height;
  const int x0 = w / 2 - 12, x1 = w / 2 + 12;
  const int y0 = h / 2 - 12, y1 = h / 2 + 12;

  float sumSin = 0.0f, sumCos = 0.0f;
  uint32_t sumS = 0, sumV = 0, cnt = 0;

  for (int y = y0; y < y1; y++) {
    const uint8_t* row = fb->buf + y * w * 2;
    for (int x = x0; x < x1; x++) {
      uint16_t p = (static_cast<uint16_t>(row[x * 2]) << 8) | row[x * 2 + 1];
      int16_t H;
      uint8_t S, V;
      rgb565ToHsv(p, H, S, V);
      float rad = H * (PI / 180.0f);
      sumSin += sinf(rad);
      sumCos += cosf(rad);
      sumS += S;
      sumV += V;
      cnt++;
    }
  }

  int meanH = static_cast<int>(atan2f(sumSin, sumCos) * (180.0f / PI));
  if (meanH < 0) meanH += 360;
  int meanS = sumS / cnt;
  int meanV = sumV / cnt;

  target.name = "CUSTOM";
  target.hMin = (meanH - 18 + 360) % 360;
  target.hMax = (meanH + 18) % 360;
  target.sMin = static_cast<uint8_t>(max(40, meanS * 6 / 10));
  target.vMin = static_cast<uint8_t>(max(35, meanV * 5 / 10));

  Serial.printf("[CAL] Center HSV=(%d, %d, %d) -> target H=[%d..%d] S>=%u V>=%u\n",
                meanH, meanS, meanV, target.hMin, target.hMax, target.sMin, target.vMin);
}

static void printAsciiMask(const camera_fb_t* fb, int16_t cx, int16_t cy, bool found) {
  const int w = fb->width;
  const int h = fb->height;
  const int stepX = 4;  // 160 / 4 = 40 cols
  const int stepY = 6;  // 120 / 6 = 20 rows

  Serial.println(F("---------------- ASCII MASK (40x20) ----------------"));
  for (int y = 0; y < h; y += stepY) {
    for (int x = 0; x < w; x += stepX) {
      if (found && abs(x - cx) < stepX && abs(y - cy) < stepY) {
        Serial.print('+');
        continue;
      }
      uint32_t idx = (y * w + x) * 2;
      uint16_t p = (static_cast<uint16_t>(fb->buf[idx]) << 8) | fb->buf[idx + 1];
      int16_t H;
      uint8_t S, V;
      rgb565ToHsv(p, H, S, V);
      Serial.print(isTargetPixel(H, S, V) ? '#' : '.');
    }
    Serial.println();
  }
  Serial.println(F("----------------------------------------------------"));
}

static void sendSnapshot(const camera_fb_t* fb, int16_t cx, int16_t cy, uint32_t count) {
  const uint8_t magic[6] = { 0xAA, 0x55, 'S', 'N', 'A', 'P' };
  uint16_t w = static_cast<uint16_t>(fb->width);
  uint16_t h = static_cast<uint16_t>(fb->height);
  Serial.write(magic, sizeof(magic));
  Serial.write(reinterpret_cast<const uint8_t*>(&w), 2);
  Serial.write(reinterpret_cast<const uint8_t*>(&h), 2);
  Serial.write(reinterpret_cast<const uint8_t*>(&cx), 2);
  Serial.write(reinterpret_cast<const uint8_t*>(&cy), 2);
  Serial.write(reinterpret_cast<const uint8_t*>(&count), 4);
  Serial.write(fb->buf, fb->len);
  Serial.flush();
}

bool init() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0       = Y2_GPIO_NUM;
  cfg.pin_d1       = Y3_GPIO_NUM;
  cfg.pin_d2       = Y4_GPIO_NUM;
  cfg.pin_d3       = Y5_GPIO_NUM;
  cfg.pin_d4       = Y6_GPIO_NUM;
  cfg.pin_d5       = Y7_GPIO_NUM;
  cfg.pin_d6       = Y8_GPIO_NUM;
  cfg.pin_d7       = Y9_GPIO_NUM;
  cfg.pin_xclk     = XCLK_GPIO_NUM;
  cfg.pin_pclk     = PCLK_GPIO_NUM;
  cfg.pin_vsync    = VSYNC_GPIO_NUM;
  cfg.pin_href     = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn     = PWDN_GPIO_NUM;
  cfg.pin_reset    = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = CAM_XCLK_HZ;
  cfg.pixel_format = PIXFORMAT_RGB565;
  cfg.frame_size   = FRAMESIZE_QQVGA;    // 160x120 (38.4 KB/frame)
  cfg.fb_count     = 2;
  cfg.fb_location  = CAMERA_FB_IN_DRAM;  // 高速アクセス用 (Wi-Fi未使用のため余裕あり)
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    Serial.printf("[ERR] esp_camera_init failed: 0x%x\n", err);
    return false;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
    s->set_saturation(s, 1);
    // 暗所で露光時間が伸びてフレームレートが落ちるのを防ぐ。
    // ゲイン上限を上げて短い露光でfpsを維持する (ノイズは増える)。
    s->set_gainceiling(s, GAINCEILING_16X);

    // esp32-camera の set_window() は CIF モード (QQVGA含む) で
    // CLKRC=0x03 (XCLK/4) を書き込むため、XCLK=24MHz でも 15fps 止まりになる。
    // CLKRC=0x01 (XCLK/2) にすると CIF モードの画素レートが2倍になり 30fps になる。
    // set_reg の bit8 がバンク指定 (1 = BANK_SENSOR)。0x111 = SENSOR bank 0x11 (CLKRC)。
    s->set_reg(s, 0x111, 0xFF, 0x01);
  }
  return true;
}

bool setPreset(const char* name) {
  for (const auto& p : PRESETS) {
    if (strcasecmp(name, p.name) == 0) {
      target = p;
      return true;
    }
  }
  return false;
}

const ColorTarget& getTarget() { return target; }

const char* zoneName(Zone z) {
  switch (z) {
    case Zone::LEFT:   return "LEFT  ";
    case Zone::CENTER: return "CENTER";
    case Zone::RIGHT:  return "RIGHT ";
    default:           return "NONE  ";
  }
}

Detection step(bool calibrateCenter, bool printAscii, bool sendSnap) {
  Detection res = { false, false, Zone::NONE, -1, -1, 0.0f, 0, 0.0f, 0.0f };

  uint32_t t0 = micros();
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return res;
  uint32_t tCap = micros();

  if (calibrateCenter) {
    calibrateCenterRegion(fb);
  }

  const int w = fb->width;
  const int h = fb->height;
  uint32_t sumX = 0, sumY = 0, count = 0;

  for (int y = 0; y < h; y += 2) {
    const uint8_t* row = fb->buf + y * w * 2;
    for (int x = 0; x < w; x += 2) {
      uint16_t p = (static_cast<uint16_t>(row[x * 2]) << 8) | row[x * 2 + 1];
      int16_t H;
      uint8_t S, V;
      rgb565ToHsv(p, H, S, V);
      if (isTargetPixel(H, S, V)) {
        sumX += x;
        sumY += y;
        count++;
      }
    }
  }
  uint32_t tProc = micros();

  res.ok     = true;
  res.pixels = count;
  res.found  = (count >= MIN_BLOB_PIXELS);
  res.capMs  = (tCap - t0) / 1000.0f;
  res.procMs = (tProc - tCap) / 1000.0f;

  if (res.found) {
    const int16_t rawCx = static_cast<int16_t>(sumX / count);
    const int16_t rawCy = static_cast<int16_t>(sumY / count);
    const bool swapped = (CAMERA_ROTATION_DEG % 180) != 0;
    const int logicalW = swapped ? h : w;

    // 重心をカメラ取り付け角に合わせて論理座標へ回転する。
    // 90° CW: (rawX, rawY) -> (h-1-rawY, rawX)
    // 270° CW: (rawX, rawY) -> (rawY, w-1-rawX)
    int16_t lx = rawCx;
    int16_t ly = rawCy;
    if (CAMERA_ROTATION_DEG == 90) {
      lx = static_cast<int16_t>(h - 1 - rawCy);
      ly = rawCx;
    } else if (CAMERA_ROTATION_DEG == 180) {
      lx = static_cast<int16_t>(w - 1 - rawCx);
      ly = static_cast<int16_t>(h - 1 - rawCy);
    } else if (CAMERA_ROTATION_DEG == 270) {
      lx = rawCy;
      ly = static_cast<int16_t>(w - 1 - rawCx);
    }

    res.cx   = lx;
    res.cy   = ly;
    res.errX = (res.cx - logicalW * 0.5f) / (logicalW * 0.5f);
    if (res.errX < -0.25f)      res.zone = Zone::LEFT;
    else if (res.errX > 0.25f)  res.zone = Zone::RIGHT;
    else                        res.zone = Zone::CENTER;

    // デバッグ用 ASCII マスクは raw 画像の座標系で表示する
    if (printAscii) {
      printAsciiMask(fb, rawCx, rawCy, true);
    }
  } else if (printAscii) {
    printAsciiMask(fb, -1, -1, false);
  }
  if (sendSnap) {
    sendSnapshot(fb, res.cx, res.cy, res.pixels);
  }

  esp_camera_fb_return(fb);
  return res;
}

}  // namespace vision
