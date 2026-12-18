#pragma once
#include <Arduino.h>

namespace vision {

struct ColorTarget {
  const char* name;
  int16_t hMin;  // hMin > hMax の場合は 0° をまたぐ範囲として判定 (例: 赤 342..18)
  int16_t hMax;
  uint8_t sMin;
  uint8_t vMin;
};

enum class Zone : uint8_t {
  NONE,
  LEFT,
  CENTER,
  RIGHT,
};

struct Detection {
  bool     ok;      // フレーム取得成功
  bool     found;   // 最小面積以上のターゲット検出
  Zone     zone;    // 左右判定 (NONE / LEFT / CENTER / RIGHT)
  int16_t  cx;      // 重心 X [px] (カメラ回転補正後、未検出時は -1)
  int16_t  cy;      // 重心 Y [px] (カメラ回転補正後、未検出時は -1)
  float    errX;    // 正規化水平位置 -1.0(左) .. +1.0(右)
  uint32_t pixels;  // 検出ピクセル数 (2px 間引きカウント)
  float    capMs;   // フレーム取得時間 [ms]
  float    procMs;  // オンチップ画像処理時間 [ms]
};

bool init();
bool setPreset(const char* name);  // "red" | "orange" | "yellow" | "green" | "blue"
const ColorTarget& getTarget();
const char* zoneName(Zone z);

// 1 フレーム取得して色抽出・重心計算を実行 (必要時のみデバッグ出力)
Detection step(bool calibrateCenter = false, bool printAscii = false, bool sendSnap = false);

}  // namespace vision
