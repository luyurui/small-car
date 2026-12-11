#include "dual_servo.h"
#include "claw.h"

DualServoController::DualServoController(uint8_t pin1, uint8_t pin2, uint8_t boardType,
                                         const DualServoConfig &initialConfig)
    : pin1_(pin1),
      pin2_(pin2),
      boardType_(boardType),
      cfg_(initialConfig),
      released_(false),
      lastPulseAt_(0)
{
}

void DualServoController::attach()
{
  released_ = false;
  servo1_.attach(pin1_);
  servo2_.attach(pin2_);
}

void DualServoController::release()
{
  if (!released_)
  {
    released_ = true;
    servo1_.detach();
    servo2_.detach();
    Serial.println(F("DUAL_SERVO released (after point 4, claw only)"));
  }
}

void DualServoController::update(uint32_t now)
{
  if (released_)
    return;
  if (now - lastPulseAt_ >= SERVO_PULSE_PERIOD_MS)
  {
    lastPulseAt_ = now;
    servo1_.emitPulse();
    servo2_.emitPulse();
  }
}

void DualServoController::delayWithServos(unsigned long ms)
{
  const uint32_t start = millis();
  while (millis() - start < ms)
  {
    claw::update(millis());
    update(millis());
    delay(2);
  }
}

void DualServoController::writeServo1(int angle)
{
  servo1_.write(angle);
}

void DualServoController::writeServo2(int angle)
{
  servo2_.write(angle);
}

void DualServoController::writeBoth(int angle1, int angle2)
{
  servo1_.write(angle1);
  servo2_.write(angle2);
}

const __FlashStringHelper *DualServoController::servo2PinName() const
{
  return boardType_ == 1 ? F("A4") : F("13");
}
