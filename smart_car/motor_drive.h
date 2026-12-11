#pragma once

#include <Arduino.h>

struct MotorDriveConfig
{
  uint8_t pinLIn1;
  uint8_t pinLIn2;
  uint8_t pinRIn1;
  uint8_t pinRIn2;
  int minPwm;
  int maxPwm;
  int driveMaxPwm;
  int leftTrim;
  int rightTrim;
};

// ============================================================================
// 电机输出层：适配两线驱动。
// 左电机：前进 IN1=LOW, IN2=PWM；后退 IN1=HIGH, IN2=LOW。
// 右电机：前进 IN1=PWM, IN2=LOW；后退 IN1=LOW, IN2=HIGH。
// ============================================================================
class MotorDrive
{
public:
  explicit MotorDrive(const MotorDriveConfig &config);

  void begin();
  void setDrive(int left, int right);
  void stop();

  int lastLeftPwm() const { return lastLeftPwm_; }
  int lastRightPwm() const { return lastRightPwm_; }

private:
  static bool isPwmPin(uint8_t pin);
  static void writeDuty(uint8_t pin, int duty);
  void writeMotor(uint8_t in1, uint8_t in2, int command, bool isLeft, int pwmTrim);

  MotorDriveConfig config_;
  int lastLeftPwm_;
  int lastRightPwm_;
};
