// ホスト上で ReleaseDetector を検証する単体テスト。
// 実行例: g++ -std=c++17 -Wall -Wextra -Iinclude test/release_detector_test.cpp -o /tmp/release_test && /tmp/release_test
#include <cassert>
#include <cstdio>
#include "release_detector.h"

using vision::ReleaseDetector;
using vision::ReleaseState;

int main() {
  const uint32_t dt = 33;  // 約 30fps

  // 1. 検出直後は READY、400ms 未満では ARMED にならない
  {
    ReleaseDetector d;
    uint32_t t = 0;
    for (int i = 0; i < 12; ++i) {
      assert(d.update(true, 60, 80, 100, t) == ReleaseState::READY);
      t += dt;
    }
    assert(d.update(true, 60, 80, 100, t) == ReleaseState::READY);  // 396ms
    t += dt;
    assert(d.update(true, 60, 80, 100, t) == ReleaseState::ARMED);   // 429ms
  }

  // 2. ノイズ程度の増減ではトリガーせず、2フレームだけの増加でもだめ
  {
    ReleaseDetector d;
    uint32_t t = 0;
    for (int i = 0; i < 14; ++i) { d.update(true, 80, 80, 100, t); t += dt; }
    assert(d.state() == ReleaseState::ARMED);

    const uint32_t noisy[] = {101, 100, 99, 101, 102, 101, 103, 101, 100};
    for (uint32_t px : noisy) {
      assert(d.update(true, 81, 80, px, t) == ReleaseState::ARMED);
      t += dt;
    }
    assert(d.update(true, 80, 80, 103, t) == ReleaseState::ARMED); t += dt;
    assert(d.update(true, 80, 80, 106, t) == ReleaseState::ARMED); t += dt;
    // 3フレーム目が同値なら連続増加は途切れる
    assert(d.update(true, 80, 80, 106, t) == ReleaseState::ARMED); t += dt;

    // 3. 欠落フレームをまたいだ増加は数えない
    assert(d.update(true, 80, 80, 104, t) == ReleaseState::ARMED); t += dt;
    assert(d.update(true, 80, 80, 107, t) == ReleaseState::ARMED); t += dt;
    assert(d.update(false, -1, -1, 0, t) == ReleaseState::IDLE); t += dt;
    assert(d.update(true, 80, 80, 110, t) == ReleaseState::READY); t += dt;

    // もう一度安定させて ARMED に
    for (int i = 0; i < 14; ++i) {
      auto st = d.update(true, 80, 80, 110, t);
      if (i >= 12) assert(st == ReleaseState::ARMED);
      t += dt;
    }
    assert(d.state() == ReleaseState::ARMED);

    // 4. 3フレーム連続増加 + 合計 6% 以上で TRIGGERED
    assert(d.update(true, 80, 80, 113, t) == ReleaseState::ARMED); t += dt;
    assert(d.update(true, 80, 80, 117, t) == ReleaseState::ARMED); t += dt;
    assert(d.update(true, 80, 80, 121, t) == ReleaseState::TRIGGERED); t += dt;
    assert(d.triggered());

    // 5. ラッチ中は missing や別フレームでも解除されない
    assert(d.update(false, -1, -1, 0, t) == ReleaseState::TRIGGERED); t += dt;
    assert(d.update(true, 0, 0, 500, t) == ReleaseState::TRIGGERED); t += dt;

    // 6. 手動 reset でのみ IDLE に戻る
    d.reset();
    assert(d.state() == ReleaseState::IDLE);
    assert(d.update(true, 80, 80, 100, t) == ReleaseState::READY);
  }

  // 7. cx が大きく動いたら READY の安定タイマーをやり直す
  {
    ReleaseDetector d;
    uint32_t t = 0;
    for (int i = 0; i < 5; ++i) { d.update(true, 60, 80, 100, t); t += dt; }
    assert(d.update(true, 90, 80, 100, t) == ReleaseState::READY); t += dt;
    for (int i = 0; i < 12; ++i) {
      assert(d.update(true, 90, 80, 100, t) == ReleaseState::READY);
      t += dt;
    }
  }

  // 8. ゆっくりした px ドリフトは各フレームの差が小さくても静止扱いしない
  {
    ReleaseDetector d;
    uint32_t t = 0;
    uint32_t px = 100;
    for (int i = 0; i < 20; ++i) {
      auto st = d.update(true, 60, 80, px, t);
      assert(st == ReleaseState::READY);  // ドリフト中は ARMED にならない
      px += 3;  // 20% 許容内だがアンカーからは累積で外れる
      t += dt;
    }
  }

  // 9. cy のゆっくりしたドリフトも静止扱いしない
  {
    ReleaseDetector d;
    uint32_t t = 0;
    int16_t cy = 80;
    for (int i = 0; i < 20; ++i) {
      auto st = d.update(true, 60, cy, 100, t);
      assert(st == ReleaseState::READY);  // ドリフト中は ARMED にならない
      cy += 1;  // 許容差内でもアンカーから累積で外れる
      t += dt;
    }
  }

  printf("release_detector_test: ALL PASS\n");
  return 0;
}
