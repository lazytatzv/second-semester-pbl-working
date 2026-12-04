#include "servo_controller.h"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

static Adafruit_PWMServoDriver pwm;

// 各チャンネルの「今の角度」と「目標角度」。
// setLeg() は目標を更新するだけで、実際のPWMは update() が
// SERVO_SLEW_DEG_PER_S 以下の速度で少しずつ追従させる。
static float currentDeg[16];
static float targetDeg[16];
static bool  hasTarget[16];

static uint32_t lastUpdateMs = 0;

static void writeRaw(uint8_t ch, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  pwm.setPWM(ch, 0, map((long)(deg * 10), 0, 1800, SERVO_MIN_PULSE, SERVO_MAX_PULSE));
}

// 起動時など、追従を待たずにその場で1チャンネルだけ出力する
static void writeNow(uint8_t ch, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  currentDeg[ch] = deg;
  targetDeg[ch]  = deg;
  hasTarget[ch]  = true;
  writeRaw(ch, deg);
}

static void standbyPose(uint8_t i, float& yawDeg, float& kneeDeg) {
  const LegConfig& leg = LEGS[i];
  yawDeg  = NEUTRAL;
  kneeDeg = NEUTRAL + leg.kneeDir * KNEE_STANCE;
}

namespace servo {

void init() {
#ifdef ARDUINO_ARCH_ESP32
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
#endif
  pwm.begin();
  pwm.setPWMFreq(50);

  // サーボ電源の立ち上がり中にトルクを入れると電圧降下でMCUが落ちるため、
  // まず電源が安定するのを待つ。
  delay(SERVO_STARTUP_SETTLE_MS);

  // 起動直後に8個が一斉に動くと突入電流で電源が落ちるため、
  // yaw -> knee の順に1本ずつ待機姿勢へ動かす (トルクを入れる瞬間をずらす)。
  for (uint8_t i = 0; i < 4; i++) {
    float yaw, knee;
    standbyPose(i, yaw, knee);
    writeNow(LEGS[i].chYaw, yaw + LEGS[i].yawTrim);
    delay(SERVO_STARTUP_STAGGER_MS);
  }
  for (uint8_t i = 0; i < 4; i++) {
    float yaw, knee;
    standbyPose(i, yaw, knee);
    writeNow(LEGS[i].chKnee, knee + LEGS[i].kneeTrim);
    delay(SERVO_STARTUP_STAGGER_MS);
  }

  lastUpdateMs = millis();
}

void setLeg(uint8_t i, float yawDeg, float kneeDeg) {
  const LegConfig& leg = LEGS[i];
  uint8_t chYaw  = leg.chYaw;
  uint8_t chKnee = leg.chKnee;

  targetDeg[chYaw]  = constrain(yawDeg  + leg.yawTrim,  0.0f, 180.0f);
  targetDeg[chKnee] = constrain(kneeDeg + leg.kneeTrim, 0.0f, 180.0f);
  hasTarget[chYaw]  = true;
  hasTarget[chKnee] = true;
}

void update() {
  uint32_t now = millis();
  float dt = (now - lastUpdateMs) / 1000.0f;
  lastUpdateMs = now;

  // check コマンドなどの blocking 処理の後で大きく飛ばないようにする
  if (dt <= 0.0f) return;
  if (dt > 0.1f) dt = 0.1f;

  float maxStep = SERVO_SLEW_DEG_PER_S * dt;

  for (uint8_t ch = 0; ch < 16; ch++) {
    if (!hasTarget[ch]) continue;

    float d = targetDeg[ch] - currentDeg[ch];
    if (fabs(d) <= 0.01f) continue;

    if (fabs(d) <= maxStep) currentDeg[ch] = targetDeg[ch];
    else                   currentDeg[ch] += (d > 0.0f ? maxStep : -maxStep);

    writeRaw(ch, currentDeg[ch]);
  }
}

void standby() {
  for (uint8_t i = 0; i < 4; i++) {
    float yaw, knee;
    standbyPose(i, yaw, knee);
    setLeg(i, yaw, knee);
  }
}

// selfCheck 用: 目標へ追従させながら指定時間だけ待つ
static void runFor(uint16_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    update();
    delay(LOOP_DT_MS);
  }
}

// 1本ずつ足を上げて前後に振る
void selfCheck() {
  Serial.println(F("--- Self-check ---"));
  standby();
  runFor(600);

  for (uint8_t i = 0; i < 4; i++) {
    const LegConfig& leg = LEGS[i];
    Serial.print(F("Leg "));
    Serial.println(leg.name);

    float yawStand, stanceKnee;
    standbyPose(i, yawStand, stanceKnee);
    float liftKnee = stanceKnee + leg.kneeDir * 35.0f;

    setLeg(i, yawStand, liftKnee);                        runFor(500);
    setLeg(i, yawStand + leg.yawDir * 25.0f, liftKnee);   runFor(500);
    setLeg(i, yawStand - leg.yawDir * 25.0f, liftKnee);   runFor(500);
    setLeg(i, yawStand, stanceKnee);                      runFor(500);
  }
  Serial.println(F("--- Done ---"));
}

}  // namespace servo
