#pragma once

#include <Arduino.h>

// ============================================================================
// 夹爪模块：从 claw 工程合并而来。
//
// 伺服脉冲输出使用软件定时发脉冲，避免 Uno 上 Servo 库独占 Timer1 影响 D9/D10 PWM。
// 重试策略可用 setAutoRetry() 交给调用方控制。
// ============================================================================
namespace claw
{
// 接线：循迹占 D2/D3/D5/D7，电机占 D6/D9/D10/D11。
// 舵机输出用 D12 避开循迹引脚；原 A4 反馈引脚已改作舵机2信号输出，此处注释停用。
constexpr uint8_t SERVO_PIN = 12;

// 脉宽硬边界。
constexpr int MIN_PULSE_US = 500;
constexpr int MAX_PULSE_US = 2500;

// 固定节拍。
constexpr unsigned long PULSE_PERIOD_MS = 20;
constexpr unsigned long FEEDBACK_PERIOD_MS = 100;
constexpr unsigned long OPEN_DURATION_MS = 1500;
constexpr unsigned long REPORT_PERIOD_MS = 200;

struct Tuning
{
  float gripAngle;        // 闭合目标角（标准 0~180°）
  float openAngle;        // 张开目标角（标准 0~180°）
  float targetTolerance;  // 空夹反馈角的正负容差
  float stableRange;      // “停住”判定的角度极差上限（度）
  unsigned long settleMs; // 闭合起动等待
  unsigned long stableMs; // 需要稳定多久才判为夹住
  unsigned long timeoutMs;// 闭合超时
  float emptyAngle;       // 实测空载完全闭合的反馈角度
};

// 默认参数在 smart_car.ino 中统一定义。
extern const Tuning DEFAULT_TUNING;

struct PulseCal
{
  int adc1;
  uint16_t pulse1Us;
  int adc2;
  uint16_t pulse2Us;
};
extern const PulseCal DEFAULT_PULSE_CAL;

struct FeedbackCal
{
  int adc1;
  float angle1;
  int adc2;
  float angle2;
};
constexpr FeedbackCal DEFAULT_CAL = {0, 0.0f, 1023, 270.0f};

enum class State : uint8_t
{
  Idle,    // 未夹取，保持张开
  Opening, // 重试：张开等待
  Closing, // 闭合中
  Holding  // 已夹住，保持夹紧
};

// 核心控制接口
void begin();
bool startGrip(uint32_t now);
void update(uint32_t now);
void holdClosed();
void setDirectAngle(float angle);
void openAndCancel();

// 参数与模式设置
const Tuning &tuning();
void setTuning(const Tuning &t);
void setReportEnabled(bool enabled);
void setAutoRetry(bool enabled);

// 状态查询
State state();
bool isHolding();
const __FlashStringHelper *stateName();
float targetAngleDeg();
uint16_t targetPulseWidthUs();
float windowMin();
float windowMax();
unsigned long phaseElapsedMs();
unsigned long stableElapsedMs();

// 反馈与标定兼容接口
void sampleFeedback();
uint16_t feedbackAdcValue();
float feedbackAngle();
const FeedbackCal &feedbackCal();
bool setFeedbackCal(const FeedbackCal &cal);
const PulseCal &pulseCal();
bool setPulseCal(const PulseCal &c);
bool pulseCalibrated();
void updateCalibrationPulse(uint16_t pulseUs, uint32_t now);
} // namespace claw
