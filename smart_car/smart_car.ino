#define CAR_ID  e13

#include "car_configs.h"
#include <Arduino.h>
#include "app_config.h"
#include "calibration_cli.h"
#include "claw.h"
#include "dual_servo.h"
#include "line_sensor5.h"
#include "motor_drive.h"
#include "tracking_controller.h"
#include "ultrasonic.h"

// ============================================================================
// 调试模式：烧录前只改这一个数
//   0 = 正常循迹
//   1 = 开环直行测试：不读传感器，两轮固定 PWM 一直前进。
//   3 = 五路 DO 数字检测 + 夹爪反馈：电机停止，每 100 ms 输出数字电平与 MASK。
//   4 = 夹爪直接角度标定（D12，标准 0~180°）：电机停止，波特率 115200。
//   5 = 串口启停：j 开始/放弃循迹控制；k 进入/退出第五点抓取。
//   6 = 180度双舵机标定与直接角度控制：电机停止，波特率 115200。
// ============================================================================
constexpr uint8_t DEBUG_MODE = 0;

static_assert(ACTIVE_CAR.basePwm >= MOTOR_MIN_PWM && ACTIVE_CAR.basePwm <= DRIVE_MAX_PWM,
              "CAR_DEF 第 9 个参数（基础速度 basePwm）超出有效范围 [MOTOR_MIN_PWM, DRIVE_MAX_PWM]");
static_assert(ACTIVE_CAR.sharpOuterPwm >= MOTOR_MIN_PWM && ACTIVE_CAR.sharpOuterPwm <= DRIVE_MAX_PWM,
              "CAR_DEF 第 10 个参数（急转弯转速 sharpOuterPwm）超出有效范围 [MOTOR_MIN_PWM, DRIVE_MAX_PWM]");

// 夹爪默认参数：闭合/张开角自动从 car_configs.h 按 CAR_ID 加载。
namespace claw
{
const Tuning DEFAULT_TUNING = {
    ACTIVE_CAR.clawGripAngle, // gripAngle：闭合目标角（标准 0~180°）
    ACTIVE_CAR.clawOpenAngle, // openAngle：张开目标角（标准 0~180°）
    1.0f,   // targetTolerance：空夹反馈角正负容差（度）
    1.0f,   // stableRange：稳定窗口角度极差上限（度）
    1000,   // settleMs：闭合起动等待（毫秒）
    200,    // stableMs：稳定判定时长（毫秒）
    1800,   // timeoutMs：闭合超时（毫秒）
    19.2f   // emptyAngle：实测空载闭合反馈角
};
// 保留此定义仅作接口兼容。
const PulseCal DEFAULT_PULSE_CAL = {662, 2500, 282, 900};
} // namespace claw

namespace
{
const MotorDriveConfig motorConfig = {
    ACTIVE_CAR.pinLIn1,
    ACTIVE_CAR.pinLIn2,
    ACTIVE_CAR.pinRIn1,
    ACTIVE_CAR.pinRIn2,
    MOTOR_MIN_PWM,
    MOTOR_MAX_PWM,
    DRIVE_MAX_PWM,
    LEFT_PWM_TRIM,
    RIGHT_PWM_TRIM};

const LineSensor5Config lineSensorConfig = {
    {PIN_LINE_LL, PIN_LINE_L, PIN_LINE_M, PIN_LINE_R, PIN_LINE_RR},
    LINE_ANALOG_INPUT,
    LINE_BLACK_IS_HIGH,
    LINE_BLACK_THRESHOLD};

const UltrasonicConfig ultrasonicConfig = {
    PIN_ULTRASONIC_TRIG,
    PIN_ULTRASONIC_ECHO,
    ULTRASONIC_SAMPLE_PERIOD_MS,
    ULTRASONIC_TIMEOUT_US,
    ULTRASONIC_MIN_VALID_CM,
    ULTRASONIC_MAX_VALID_CM};

const DualServoConfig initialDualServoConfig = {
    ACTIVE_CAR.s1Center,
    ACTIVE_CAR.s1Right,
    ACTIVE_CAR.s1Left,
    ACTIVE_CAR.s2Up,
    ACTIVE_CAR.s2Down};

MotorDrive motors(motorConfig);
LineSensor5 lineSensor(lineSensorConfig);
UltrasonicSensor ultrasonic(ultrasonicConfig);
DualServoController dualServos(PIN_SERVO1, ACTIVE_CAR.pinServo2,
                               ACTIVE_CAR.boardType, initialDualServoConfig);
TrackingController tracker(motors, dualServos, lineSensor, ultrasonic,
                           ACTIVE_CAR.basePwm, ACTIVE_CAR.sharpOuterPwm);
CalibrationCli calCli(dualServos, ACTIVE_CAR_NAME, ACTIVE_CAR.boardType,
                      ACTIVE_CAR.basePwm, ACTIVE_CAR.sharpOuterPwm);

void paceLoop(uint32_t loopStartedAt)
{
  const uint32_t elapsed = millis() - loopStartedAt;
  if (elapsed < CONTROL_PERIOD_MS)
    delay(CONTROL_PERIOD_MS - elapsed);
}

void printAdc(const int raw[LINE_SENSOR5_COUNT])
{
  Serial.print(F("LL:"));
  Serial.print(raw[0]);
  Serial.print(F("\tL:"));
  Serial.print(raw[1]);
  Serial.print(F("\tM:"));
  Serial.print(raw[2]);
  Serial.print(F("\tR:"));
  Serial.print(raw[3]);
  Serial.print(F("\tRR:"));
  Serial.print(raw[4]);
}

void reportControl(const LineSensor5Data &line)
{
  printAdc(line.raw);
  Serial.print(F("\tMASK:"));
  Serial.print(static_cast<int>(line.digitalMask));
  Serial.print(F("\tPOS:"));
  Serial.print(line.position);
  Serial.print(F("\tSTATE:"));
  Serial.print(trackingStateName(tracker.state()));
  Serial.print(F("\tPHASE:"));
  Serial.print(static_cast<int>(tracker.searchPhase()));
  Serial.print(F("\tPWM_L:"));
  Serial.print(motors.lastLeftPwm());
  Serial.print(F("\tPWM_R:"));
  Serial.print(motors.lastRightPwm());
  Serial.print(F("\tDIST:"));
  Serial.println(ultrasonic.distanceCm(), 1);
}

void runMode1()
{
  motors.setDrive(STRAIGHT_TEST_PWM, STRAIGHT_TEST_PWM);
  delay(CONTROL_PERIOD_MS);
}

void runMode3()
{
  motors.stop();

  static uint32_t lastAdcReportAt = 0;
  const uint32_t now = millis();
  if (now - lastAdcReportAt >= ADC_REPORT_PERIOD_MS)
  {
    lastAdcReportAt = now;

    int raw[LINE_SENSOR5_COUNT];
    uint8_t mask = 0;
    for (uint8_t i = 0; i < LINE_SENSOR5_COUNT; ++i)
    {
      raw[i] = digitalRead(lineSensorConfig.pins[i]);
      const bool black = LINE_BLACK_IS_HIGH ? (raw[i] == HIGH) : (raw[i] == LOW);
      if (black)
        mask |= static_cast<uint8_t>(1U << i);
    }

    printAdc(raw);
    Serial.print(F("\tMASK:"));
    Serial.print(mask);
    claw::sampleFeedback();
    Serial.print(F("\tCLAW_ADC:"));
    Serial.print(claw::feedbackAdcValue());
    Serial.print(F("\tCLAW_deg:"));
    Serial.println(claw::feedbackAngle(), 1);
  }
  delay(CONTROL_PERIOD_MS);
}

void runMode4(uint32_t loopStartedAt)
{
  motors.stop();
  const uint32_t now = millis();
  calCli.processClawInput(now);
  claw::update(now);
  paceLoop(loopStartedAt);
}

void runMode6(uint32_t loopStartedAt)
{
  motors.stop();
  const uint32_t now = millis();
  calCli.processDualServoInput(now);
  dualServos.update(now);
  paceLoop(loopStartedAt);
}

void runTrackingTick(bool updatePeripherals)
{
  if (updatePeripherals)
  {
    claw::update(millis());
    dualServos.update(millis());
    ultrasonic.update(millis());
  }
  const LineSensor5Data line = lineSensor.read();
  const uint32_t now = millis();
  tracker.update(line, now);

  if (DEBUG_MODE == 0)
  {
    static uint32_t lastAdcReportAt = 0;
    static bool reported = false;
    static uint8_t lastReportedMask = 0;
    static TrackingState lastReportedState = TrackingState::Following;

    if (!reported || line.digitalMask != lastReportedMask ||
        tracker.state() != lastReportedState ||
        now - lastAdcReportAt >= ADC_REPORT_PERIOD_MS)
    {
      lastAdcReportAt = now;
      reported = true;
      lastReportedMask = line.digitalMask;
      lastReportedState = tracker.state();
      reportControl(line);
    }
  }
}

void runMode5(uint32_t loopStartedAt)
{
  while (Serial.available() > 0)
    tracker.handleDebugControlCommand(static_cast<char>(Serial.read()), millis(), DEBUG_MODE);

  claw::update(millis());
  dualServos.update(millis());
  ultrasonic.update(millis());

  static uint32_t lastClawReportAt = 0;
  const uint32_t now = millis();
  if (now - lastClawReportAt >= claw::FEEDBACK_PERIOD_MS)
  {
    lastClawReportAt = now;
    CalibrationCli::printClawTuningLine();
  }

  if (!tracker.debugControlEnabled())
  {
    motors.stop();
    paceLoop(loopStartedAt);
    return;
  }

  runTrackingTick(false);
  paceLoop(loopStartedAt);
}
} // namespace

void setup()
{
  motors.begin();

  if (DEBUG_MODE != 3 && DEBUG_MODE != 4)
  {
    dualServos.attach();
    const DualServoConfig &cfg = dualServos.config();
    dualServos.writeBoth(cfg.s1Center, cfg.s2Up);
  }

  lineSensor.begin();
  ultrasonic.begin();
  motors.stop();
  Serial.begin(115200);

  if (DEBUG_MODE != 3)
    claw::begin();

  claw::setReportEnabled(DEBUG_MODE != 3 && DEBUG_MODE != 4 && DEBUG_MODE != 5);
  claw::setAutoRetry(false);

  Serial.print(F("================ CAR_ID: "));
  Serial.print(F(ACTIVE_CAR_NAME));
  Serial.println(F(" ================"));
  calCli.printCarConfigLine();

  switch (DEBUG_MODE)
  {
  case 1:
    Serial.println(F("系统启动（调试模式1：开环直行，不读传感器）..."));
    break;
  case 3:
    Serial.println(F("系统启动（模式3：五路 DO 数字电平 + 夹爪反馈，115200；不控制舵机）..."));
    break;
  case 4:
    Serial.println(F("系统启动（模式4：夹爪直接角度标定，D12 标准 0~180°，波特率 115200）"));
    calCli.beginClawMode();
    break;
  case 5:
    Serial.println(F("Mode 5 ready (115200): j=toggle following, k=toggle fifth-point grip; stopped, claw open"));
    break;
  case 6:
    Serial.println(F("系统启动（模式6：180度双舵机标定调试模式，波特率 115200）"));
    calCli.beginDualServoMode();
    break;
  default:
    Serial.println(F("系统启动（五路 DO 数字循迹，115200；MASK bit0..4=LL,L,M,R,RR；PWM 正值前进、负值后退）..."));
    break;
  }

  if (DEBUG_MODE != 3 && DEBUG_MODE != 4)
    dualServos.delayWithServos(1000);
  else
    delay(1000);
}

void loop()
{
  const uint32_t loopStartedAt = millis();

  switch (DEBUG_MODE)
  {
  case 1:
    runMode1();
    return;
  case 3:
    runMode3();
    return;
  case 4:
    runMode4(loopStartedAt);
    return;
  case 5:
    runMode5(loopStartedAt);
    return;
  case 6:
    runMode6(loopStartedAt);
    return;
  default:
    runTrackingTick(true);
    paceLoop(loopStartedAt);
    return;
  }
}
