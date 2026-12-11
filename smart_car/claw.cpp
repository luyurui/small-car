#include "claw.h"
#include "soft_servo.h"

#include <math.h>

namespace claw
{
namespace
{
FeedbackCal cal = DEFAULT_CAL;
PulseCal pulseMapping = DEFAULT_PULSE_CAL;

State gripState = State::Idle;
Tuning current = DEFAULT_TUNING;
float targetAngle = DEFAULT_TUNING.openAngle;
uint16_t targetPulseUs = MAX_PULSE_US;
float feedbackAdc = 0.0f;

uint32_t phaseStartedAt = 0;
uint32_t stableStartedAt = 0;
float stableMinAngle = 0.0f;
float stableMaxAngle = 0.0f;
uint32_t lastPulseAt = 0;
uint32_t lastFeedbackAt = 0;
uint32_t lastReportAt = 0;
bool reportEnabled = true;
bool autoRetry = true;

bool validPulseCal(const PulseCal &c)
{
  return c.adc1 >= 0 && c.adc1 <= 1023 && c.adc2 >= 0 && c.adc2 <= 1023 &&
         abs(c.adc2 - c.adc1) >= 8 &&
         c.pulse1Us >= MIN_PULSE_US && c.pulse1Us <= MAX_PULSE_US &&
         c.pulse2Us >= MIN_PULSE_US && c.pulse2Us <= MAX_PULSE_US &&
         abs(static_cast<int>(c.pulse2Us) - static_cast<int>(c.pulse1Us)) >= 20;
}

void setTargetAngle(float angle)
{
  if (!isfinite(angle))
    angle = 90.0f;
  angle = constrain(angle, 0.0f, 180.0f);
  targetAngle = angle;
  // 直接按标准 180° 舵机脉宽区间 (544 ~ 2400 us) 线性映射，不再依赖 A4 反馈与 PulseCal
  const float pulse = 544.0f + angle * (2400.0f - 544.0f) / 180.0f;
  targetPulseUs = static_cast<uint16_t>(constrain(lroundf(pulse), MIN_PULSE_US, MAX_PULSE_US));
}

void emitPulse()
{
  emitSoftServoPulse(SERVO_PIN, targetPulseUs);
}

float readFeedbackAdc()
{
  // A4 已改作舵机2信号引脚，原 A4 反馈读取停用
  return 0.0f;
}

float adcToAngle(float adc)
{
  const float span = static_cast<float>(cal.adc2 - cal.adc1);
  if (span == 0.0f)
    return cal.angle1;
  const float angle = cal.angle1 + (adc - cal.adc1) * (cal.angle2 - cal.angle1) / span;
  return angle < 0.0f ? 0.0f : (angle > 270.0f ? 270.0f : angle);
}

void startClosing(uint32_t now, float angle)
{
  gripState = State::Closing;
  phaseStartedAt = stableStartedAt = now;
  stableMinAngle = stableMaxAngle = angle;
  setTargetAngle(current.gripAngle);
  Serial.println(F("Claw: closing"));
}

void updateAutoGrip(uint32_t now, float angle)
{
  switch (gripState)
  {
  case State::Idle:
  case State::Holding:
    return;

  case State::Opening:
    if (now - phaseStartedAt >= OPEN_DURATION_MS)
      startClosing(now, angle);
    return;

  case State::Closing:
  {
    if (angle < stableMinAngle)
      stableMinAngle = angle;
    if (angle > stableMaxAngle)
      stableMaxAngle = angle;
    if (now - phaseStartedAt < current.settleMs ||
        stableStartedAt - phaseStartedAt < current.settleMs ||
        stableMaxAngle - stableMinAngle > current.stableRange)
    {
      stableStartedAt = now;
      stableMinAngle = stableMaxAngle = angle;
    }

    const float emptyMin = current.emptyAngle - current.targetTolerance;
    const float emptyMax = current.emptyAngle + current.targetTolerance;
    const bool stable = now - phaseStartedAt >= current.settleMs &&
                        now - stableStartedAt >= current.stableMs;
    const bool empty = stableMinAngle >= emptyMin && stableMaxAngle <= emptyMax;
    const bool blocked = stableMaxAngle < emptyMin || stableMinAngle > emptyMax;

    if (stable && empty)
    {
      setTargetAngle(current.openAngle);
      Serial.println(F("Claw: stable in empty band -> empty, opening"));
      gripState = autoRetry ? State::Opening : State::Idle;
      phaseStartedAt = now;
    }
    else if (stable && blocked)
    {
      gripState = State::Holding;
      Serial.print(F("Claw: grip detected (window "));
      Serial.print(stableMinAngle, 1);
      Serial.print(F(".."));
      Serial.print(stableMaxAngle, 1);
      Serial.println(F(") outside empty band -> holding"));
    }
    else if (now - phaseStartedAt >= current.timeoutMs)
    {
      setTargetAngle(current.openAngle);
      Serial.print(F("Claw: timeout (window "));
      Serial.print(stableMinAngle, 1);
      Serial.print(F(".."));
      Serial.print(stableMaxAngle, 1);
      Serial.print(F(", range "));
      Serial.print(stableMaxAngle - stableMinAngle, 1);
      Serial.print(F(", empty band "));
      Serial.print(emptyMin, 1);
      Serial.print(F(".."));
      Serial.print(emptyMax, 1);
      Serial.println(F(") -> opening"));
      gripState = autoRetry ? State::Opening : State::Idle;
      phaseStartedAt = now;
    }
    return;
  }
  }
}
} // namespace

// ============================================================================
// 核心控制接口
// ============================================================================
void begin()
{
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  analogReference(DEFAULT); // Uno 默认使用 AVcc 作为 ADC 参考电压。
  gripState = State::Idle;
  setTargetAngle(current.openAngle);
  lastPulseAt = millis();
  Serial.println(F("Claw: idle, open"));
  if (!pulseCalibrated())
    Serial.println(F("Claw: PWM disabled; calibrate PulseCal in mode 4 first"));
}

bool startGrip(uint32_t now)
{
  if (!pulseCalibrated() || gripState != State::Idle)
    return false;
  startClosing(now, adcToAngle(readFeedbackAdc()));
  return true;
}

void update(uint32_t now)
{
  if (pulseCalibrated() && now - lastPulseAt >= PULSE_PERIOD_MS)
  {
    lastPulseAt = now;
    emitPulse();
  }

  if (now - lastFeedbackAt < FEEDBACK_PERIOD_MS)
    return;
  lastFeedbackAt = now;

  sampleFeedback();
  const float angle = adcToAngle(feedbackAdc);
  updateAutoGrip(now, angle);

  if (reportEnabled && gripState != State::Idle && now - lastReportAt >= REPORT_PERIOD_MS)
  {
    lastReportAt = now;
    Serial.print(F("CLAW ADC="));
    Serial.print(feedbackAdc, 1);
    Serial.print(F("\tAngle_deg="));
    Serial.print(angle, 1);
    Serial.print(F("\tState="));
    Serial.print(stateName());
    Serial.print(F("\tTarget_deg="));
    Serial.print(targetAngle);
    Serial.print(F("\tPWM_us="));
    Serial.println(targetPulseUs);
  }
}

void holdClosed()
{
  setTargetAngle(current.gripAngle);
  gripState = State::Holding;
  Serial.println(F("Claw: hold closed"));
}

void setDirectAngle(float angle)
{
  gripState = State::Idle;
  setTargetAngle(angle);
}

void openAndCancel()
{
  gripState = State::Idle;
  setTargetAngle(current.openAngle);
  lastReportAt = 0;
  Serial.println(F("Claw: open, cancelled"));
}

// ============================================================================
// 参数与状态查询
// ============================================================================
const Tuning &tuning() { return current; }

void setTuning(const Tuning &t)
{
  current = t;
  current.openAngle       = constrain(current.openAngle, 0.0f, 180.0f);
  current.gripAngle       = constrain(current.gripAngle, 0.0f, 180.0f);
  current.emptyAngle      = constrain(current.emptyAngle, 0.0f, 270.0f);
  current.targetTolerance = constrain(current.targetTolerance, 0.5f, 60.0f);
  current.stableRange     = constrain(current.stableRange, 0.2f, 30.0f);
  current.settleMs        = constrain(current.settleMs, 100UL, 3000UL);
  current.stableMs        = constrain(current.stableMs, 100UL, 5000UL);
  current.timeoutMs       = constrain(current.timeoutMs, 500UL, 8000UL);
  if (current.timeoutMs < current.settleMs + current.stableMs)
    current.timeoutMs = current.settleMs + current.stableMs;

  switch (gripState)
  {
  case State::Idle:
  case State::Opening:
    setTargetAngle(current.openAngle);
    break;
  case State::Closing:
  case State::Holding:
    setTargetAngle(current.gripAngle);
    break;
  }
}

void setReportEnabled(bool enabled) { reportEnabled = enabled; }
void setAutoRetry(bool enabled) { autoRetry = enabled; }

State state() { return gripState; }
bool isHolding() { return gripState == State::Holding; }

const __FlashStringHelper *stateName()
{
  switch (gripState)
  {
  case State::Opening: return F("OPENING");
  case State::Closing: return F("CLOSING");
  case State::Holding: return F("HOLDING");
  default: return F("IDLE");
  }
}

float targetAngleDeg() { return targetAngle; }
uint16_t targetPulseWidthUs() { return targetPulseUs; }
float windowMin() { return stableMinAngle; }
float windowMax() { return stableMaxAngle; }
unsigned long phaseElapsedMs() { return millis() - phaseStartedAt; }
unsigned long stableElapsedMs() { return millis() - stableStartedAt; }

// ============================================================================
// 反馈与标定兼容接口
// ============================================================================
void sampleFeedback() { feedbackAdc = readFeedbackAdc(); }
uint16_t feedbackAdcValue() { return static_cast<uint16_t>(feedbackAdc + 0.5f); }
float feedbackAngle() { return adcToAngle(feedbackAdc); }

const FeedbackCal &feedbackCal() { return cal; }

bool setFeedbackCal(const FeedbackCal &c)
{
  if (c.adc1 == c.adc2 || !isfinite(c.angle1) || !isfinite(c.angle2) || c.angle1 == c.angle2)
    return false;
  cal = c;
  setTargetAngle(targetAngle);
  return true;
}

const PulseCal &pulseCal() { return pulseMapping; }
bool pulseCalibrated() { return true; }

bool setPulseCal(const PulseCal &c)
{
  if (!validPulseCal(c))
    return false;
  pulseMapping = c;
  setTargetAngle(targetAngle);
  return true;
}

void updateCalibrationPulse(uint16_t pulseUs, uint32_t now)
{
  targetPulseUs = constrain(pulseUs, MIN_PULSE_US, MAX_PULSE_US);
  if (now - lastPulseAt >= PULSE_PERIOD_MS)
  {
    lastPulseAt = now;
    emitPulse();
  }
}
} // namespace claw
