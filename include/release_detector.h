#pragma once
#include <stdint.h>

namespace vision {

// ボール放出検出の状態
//   IDLE      : ボールが見えていない / 追跡が途切れた
//   READY     : ボールを検出。px/cx が一定時間安定しているか確認中
//   ARMED     : 安定して保持されていると判断。px の連続増加を待つ
//   TRIGGERED : 放出と判定してラッチ。reset() を呼ぶまで解除しない
enum class ReleaseState : uint8_t {
  IDLE = 0,
  READY = 1,
  ARMED = 2,
  TRIGGERED = 3,
};

const char* releaseStateName(ReleaseState st);

// パラメータはすべてデフォルト値で、必要なら変更できる。
// 30fps 前提: 400ms = 12 フレーム、3 フレーム = 100ms。
struct ReleaseConfig {
  uint32_t holdStableMs      = 400;  // 静止判定に必要な連続安定時間 [ms]
  int16_t  stableCxTolPx     = 5;    // 静止判定の重心X許容差 [px]
  int16_t  stableCyTolPx     = 6;    // 静止判定の重心Y許容差 [px]
  uint32_t stablePxTolMin    = 12;   // 静止判定の面積許容差の下限 [px]
  uint8_t  stablePxDivisor   = 5;    // 面積許容差 = max(min, px / divisor) (20%)
  uint8_t  growthFrames      = 3;    // 連続して増加している必要があるフレーム数
  uint32_t growthMinTotalPx  = 6;    // 連続増加の合計増加量の下限 [px]
  uint32_t growthTotalPercent = 6;   // 連続増加の合計増加率の下限 [%]
  uint32_t growthDivisor     = 64;   // 1フレームの増加量下限 = max(2, px / divisor)
};

class ReleaseDetector {
 public:
  explicit ReleaseDetector(const ReleaseConfig& cfg = ReleaseConfig()) : cfg_(cfg) {}

  // 1 フレーム分の検出結果を入力する。
  // found=false を渡したフレーム (ボール未検出・フレーム取得失敗) は
  // 追跡をリセットし、欠落フレームをまたいで増加を数えない。
  ReleaseState update(bool found, int16_t cx, int16_t cy, uint32_t pixels, uint32_t nowMs) {
    if (state_ == ReleaseState::TRIGGERED) {
      return state_;  // ラッチ中は手動 reset まで状態を維持
    }

    if (!found) {
      state_ = ReleaseState::IDLE;
      resetTracking();
      return state_;
    }

    if (state_ == ReleaseState::IDLE) {
      state_ = ReleaseState::READY;
      stableSinceMs_ = nowMs;
      stableAnchorCx_ = cx;
      stableAnchorCy_ = cy;
      stableAnchorPixels_ = pixels;
      growthStreak_ = 0;
      prevCx_ = cx;
      prevCy_ = cy;
      prevPixels_ = pixels;
      hasPrev_ = true;
      return state_;
    }

    if (state_ == ReleaseState::READY) {
      // 前フレームとの差だけでなく、安定区間の先頭 (アンカー) からの
      // ずれも制限する。ゆっくりしたドリフトを「静止」と誤認しないため。
      bool stable = hasPrev_ &&
                    absDiff(cx, prevCx_) <= cfg_.stableCxTolPx &&
                    absDiff(cy, prevCy_) <= cfg_.stableCyTolPx &&
                    absDiff(static_cast<int32_t>(pixels),
                            static_cast<int32_t>(prevPixels_)) <=
                        static_cast<int32_t>(pxTolerance(prevPixels_)) &&
                    absDiff(cx, stableAnchorCx_) <= cfg_.stableCxTolPx &&
                    absDiff(cy, stableAnchorCy_) <= cfg_.stableCyTolPx &&
                    absDiff(static_cast<int32_t>(pixels),
                            static_cast<int32_t>(stableAnchorPixels_)) <=
                        static_cast<int32_t>(pxTolerance(stableAnchorPixels_));
      if (!stable) {
        // 安定区間を最初からやり直す
        stableSinceMs_ = nowMs;
        stableAnchorCx_ = cx;
        stableAnchorCy_ = cy;
        stableAnchorPixels_ = pixels;
      }
      prevCx_ = cx;
      prevCy_ = cy;
      prevPixels_ = pixels;
      hasPrev_ = true;

      if ((uint32_t)(nowMs - stableSinceMs_) >= cfg_.holdStableMs) {
        state_ = ReleaseState::ARMED;
        growthStreak_ = 0;
      }
      return state_;
    }

    // ARMED: フレーム間の px 増加が連続何フレーム続くかを見る。
    uint32_t minDelta = prevPixels_ / cfg_.growthDivisor;
    if (minDelta < 2) {
      minDelta = 2;
    }
    int32_t deltaPx = static_cast<int32_t>(pixels) - static_cast<int32_t>(prevPixels_);

    if (deltaPx >= static_cast<int32_t>(minDelta)) {
      if (growthStreak_ == 0) {
        streakStartPx_ = prevPixels_;
      }
      growthStreak_++;

      uint32_t totalGrowth = pixels - streakStartPx_;
      uint32_t requiredGrowth = streakStartPx_ * cfg_.growthTotalPercent / 100;
      if (requiredGrowth < cfg_.growthMinTotalPx) {
        requiredGrowth = cfg_.growthMinTotalPx;
      }
      if (growthStreak_ >= cfg_.growthFrames && totalGrowth >= requiredGrowth) {
        state_ = ReleaseState::TRIGGERED;
      }
    } else {
      growthStreak_ = 0;
    }

    prevCx_ = cx;
    prevCy_ = cy;
    prevPixels_ = pixels;
    hasPrev_ = true;
    return state_;
  }

  ReleaseState state() const { return state_; }
  bool triggered() const { return state_ == ReleaseState::TRIGGERED; }

  // 手動リセット (TRIGGERED の解除を含む)
  void reset() {
    state_ = ReleaseState::IDLE;
    resetTracking();
  }

  const ReleaseConfig& config() const { return cfg_; }

 private:
  static int32_t absDiff(int32_t a, int32_t b) { return (a >= b) ? (a - b) : (b - a); }

  uint32_t pxTolerance(uint32_t px) const {
    uint32_t tol = px / cfg_.stablePxDivisor;
    return (tol < cfg_.stablePxTolMin) ? cfg_.stablePxTolMin : tol;
  }

  void resetTracking() {
    hasPrev_ = false;
    prevCx_ = -1;
    prevCy_ = -1;
    prevPixels_ = 0;
    stableSinceMs_ = 0;
    stableAnchorCx_ = -1;
    stableAnchorCy_ = -1;
    stableAnchorPixels_ = 0;
    growthStreak_ = 0;
    streakStartPx_ = 0;
  }

  ReleaseConfig cfg_;
  ReleaseState state_ = ReleaseState::IDLE;
  bool hasPrev_ = false;
  int16_t prevCx_ = -1;
  int16_t prevCy_ = -1;
  uint32_t prevPixels_ = 0;
  uint32_t stableSinceMs_ = 0;
  int16_t stableAnchorCx_ = -1;
  int16_t stableAnchorCy_ = -1;
  uint32_t stableAnchorPixels_ = 0;
  uint8_t growthStreak_ = 0;
  uint32_t streakStartPx_ = 0;
};

inline const char* releaseStateName(ReleaseState st) {
  switch (st) {
    case ReleaseState::IDLE:      return "IDLE";
    case ReleaseState::READY:     return "READY";
    case ReleaseState::ARMED:     return "ARMED";
    case ReleaseState::TRIGGERED: return "TRIGGERED";
    default:                      return "?";
  }
}

}  // namespace vision
