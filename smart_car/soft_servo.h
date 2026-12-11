#pragma once

#include <Arduino.h>

// ============================================================================
// 软件定时舵机脉冲模块
// 说明：Uno 上标准 Servo.h 库会独占 Timer1，导致 D9/D10 电机调速 PWM 失效。
//       因此统一使用软件 20ms 定时脉冲，完全释放 Timer1 给左右电机驱动。
// ============================================================================
constexpr unsigned long SERVO_PULSE_PERIOD_MS = 20;
constexpr int SERVO_MIN_PULSE_US = 544;
constexpr int SERVO_MAX_PULSE_US = 2400;

inline void emitSoftServoPulse(uint8_t pin, uint16_t pulseUs)
{
  digitalWrite(pin, HIGH);
  delayMicroseconds(pulseUs);
  digitalWrite(pin, LOW);
}

struct SoftServo
{
  uint8_t pin = 255;
  int pulseUs = 1472;

  void attach(uint8_t p)
  {
    pin = p;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  void detach()
  {
    if (pin != 255)
    {
      digitalWrite(pin, LOW);
      pin = 255;
    }
  }

  void write(int angle)
  {
    angle = constrain(angle, 0, 180);
    pulseUs = map(angle, 0, 180, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  }

  void emitPulse() const
  {
    if (pin == 255)
      return;
    emitSoftServoPulse(pin, static_cast<uint16_t>(pulseUs));
  }
};
