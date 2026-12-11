#pragma once

#include <Arduino.h>
#include "dual_servo.h"

// ============================================================================
// 通用串口令牌缓冲（供模式 4 夹爪标定与模式 6 双舵机标定共用）
// ============================================================================
template <uint8_t Capacity>
struct SerialTokenBuffer
{
  char buf[Capacity] = {};
  uint8_t len = 0;
  uint32_t lastRxAt = 0;

  void append(char ch, uint32_t now)
  {
    if (len < Capacity - 1)
      buf[len++] = ch;
    lastRxAt = now;
  }

  bool hasData() const { return len > 0; }

  bool timedOut(uint32_t now, unsigned long timeoutMs) const
  {
    return len > 0 && (now - lastRxAt >= timeoutMs);
  }

  char *consume()
  {
    buf[len] = '\0';
    len = 0;
    return buf;
  }
};

// ============================================================================
// 串口标定交互模块：模式 4（夹爪直接角度标定）与模式 6（180° 双舵机标定）
// ============================================================================
class CalibrationCli
{
public:
  CalibrationCli(DualServoController &servos, const char *carName, uint8_t boardType,
                 int basePwm, int sharpOuterPwm);

  void printCarConfigLine() const;

  // 模式 4：夹爪直接角度标定
  void beginClawMode();
  void processClawInput(uint32_t now);
  void printClawTuningParams() const;
  void printClawCalibrationHelp() const;
  static void printClawTuningLine();

  // 模式 6：双舵机标定与直接角度控制
  void beginDualServoMode();
  void processDualServoInput(uint32_t now);
  void printCurrentServoConfig() const;
  void printServoCalibrationHelp() const;

private:
  static constexpr unsigned long SERIAL_FLUSH_TIMEOUT_MS = 40;

  void applyClawCalAngle(float angle);
  void handleClawSerialToken(const char *token);
  void flushClawSerialBuffer();

  void printDualServoAngles() const;
  void applyDualServoAngles(int a1, int a2);
  void handleDualServoSerialToken(char *token);
  void flushDualServoSerialBuffer();
  void handleDualServoSingleCommand(char cmd);

  DualServoController &servos_;
  const char *carName_;
  uint8_t boardType_;
  int basePwm_;
  int sharpOuterPwm_;

  // 模式 4 状态
  float clawCurrentAngle_;
  SerialTokenBuffer<16> clawBuf_;

  // 模式 6 状态
  uint8_t activeServo_;
  int currentAngle1_;
  int currentAngle2_;
  SerialTokenBuffer<24> servoBuf_;
};
