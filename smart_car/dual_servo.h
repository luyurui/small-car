#pragma once

#include <Arduino.h>
#include "soft_servo.h"

struct DualServoConfig
{
  int s1Center; // 舵机1(水平 D4) 中位角度
  int s1Right;  // 舵机1(水平 D4) 向右目标角度
  int s1Left;   // 舵机1(水平 D4) 向左目标角度
  int s2Up;     // 舵机2(俯仰 1号板A4/2号板13) 平时/行驶抬起仰角
  int s2Down;   // 舵机2(俯仰 1号板A4/2号板13) 暂停点降下角 / 第5点水平角
};

class DualServoController
{
public:
  DualServoController(uint8_t pin1, uint8_t pin2, uint8_t boardType,
                      const DualServoConfig &initialConfig);

  void attach();
  void release();
  void update(uint32_t now);
  void delayWithServos(unsigned long ms);

  void writeServo1(int angle);
  void writeServo2(int angle);
  void writeBoth(int angle1, int angle2);

  const DualServoConfig &config() const { return cfg_; }
  DualServoConfig &mutableConfig() { return cfg_; }
  const __FlashStringHelper *servo2PinName() const;

private:
  uint8_t pin1_;
  uint8_t pin2_;
  uint8_t boardType_;
  DualServoConfig cfg_;
  SoftServo servo1_;
  SoftServo servo2_;
  bool released_;
  uint32_t lastPulseAt_;
};
