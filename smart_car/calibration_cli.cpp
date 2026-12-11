#include "calibration_cli.h"

#include <stdlib.h>
#include <string.h>
#include "app_config.h"
#include "claw.h"

CalibrationCli::CalibrationCli(DualServoController &servos, const char *carName, uint8_t boardType,
                               int basePwm, int sharpOuterPwm)
    : servos_(servos),
      carName_(carName),
      boardType_(boardType),
      basePwm_(basePwm),
      sharpOuterPwm_(sharpOuterPwm),
      clawCurrentAngle_(96.0f),
      activeServo_(1),
      currentAngle1_(90),
      currentAngle2_(90)
{
}

void CalibrationCli::printCarConfigLine() const
{
  const claw::Tuning &t = claw::tuning();
  const DualServoConfig &cfg = servos_.config();
  Serial.print(F("#define CAR_CFG_"));
  Serial.print(carName_);
  Serial.print(F("  CAR_DEF( "));
  Serial.print(cfg.s1Center); Serial.print(F(", "));
  Serial.print(cfg.s1Right);  Serial.print(F(", "));
  Serial.print(cfg.s1Left);   Serial.print(F(",   "));
  Serial.print(cfg.s2Up);     Serial.print(F(", "));
  Serial.print(cfg.s2Down);   Serial.print(F(",   "));
  Serial.print(t.gripAngle, 1); Serial.print(F("f, "));
  Serial.print(t.openAngle, 1); Serial.print(F("f,   "));
  Serial.print(boardType_);     Serial.print(F(",   "));
  Serial.print(basePwm_);       Serial.print(F(", "));
  Serial.print(sharpOuterPwm_); Serial.println(F(" )"));
}

// ============================================================================
// 模式 4：夹爪直接角度标定
// ============================================================================
void CalibrationCli::beginClawMode()
{
  clawCurrentAngle_ = claw::tuning().openAngle;
  printClawCalibrationHelp();
  printClawTuningParams();
  applyClawCalAngle(clawCurrentAngle_);
}

void CalibrationCli::printClawTuningParams() const
{
  const claw::Tuning &t = claw::tuning();
  Serial.println(F("\n================= 当前夹爪标定参数 (D12) ================="));
  Serial.println(F("const Tuning DEFAULT_TUNING = {"));
  Serial.print(F("    ")); Serial.print(t.gripAngle, 1); Serial.println(F("f,  // gripAngle：闭合目标角 (0~180°)"));
  Serial.print(F("    ")); Serial.print(t.openAngle, 1); Serial.println(F("f,  // openAngle：张开目标角 (0~180°)"));
  Serial.print(F("    ")); Serial.print(t.targetTolerance, 1); Serial.println(F("f,   // targetTolerance"));
  Serial.print(F("    ")); Serial.print(t.stableRange, 1); Serial.println(F("f,   // stableRange"));
  Serial.print(F("    ")); Serial.print(t.settleMs); Serial.println(F(",   // settleMs"));
  Serial.print(F("    ")); Serial.print(t.stableMs); Serial.println(F(",    // stableMs"));
  Serial.print(F("    ")); Serial.print(t.timeoutMs); Serial.println(F(",   // timeoutMs"));
  Serial.print(F("    ")); Serial.print(t.emptyAngle, 1); Serial.println(F("f   // emptyAngle"));
  Serial.println(F("};"));
  Serial.println(F("---------- 复制下方整行替换 car_configs.h 对应车号 ----------"));
  printCarConfigLine();
  Serial.println(F("=========================================================="));
}

void CalibrationCli::printClawCalibrationHelp() const
{
  Serial.println(F("\n--- 模式4：夹爪直接角度标定菜单 (D12, 标准 0~180°, 波特率 115200) ---"));
  Serial.println(F("  直接发送数字 (如 90 或 45.5) : 夹爪立刻转到指定角度"));
  Serial.println(F("  + / - : 当前角度微调 +1° / -1°"));
  Serial.println(F("  ] / [ : 当前角度粗调 +5° / -5°"));
  Serial.println(F("  1 : 将当前角度保存为【张开角 (openAngle)】"));
  Serial.println(F("  2 : 将当前角度保存为【闭合角 (gripAngle)】"));
  Serial.println(F("  o : 测试转到已保存的【张开角】"));
  Serial.println(F("  c : 测试转到已保存的【闭合角】"));
  Serial.println(F("  p : 打印可复制的参数代码 (DEFAULT_TUNING)"));
  Serial.println(F("  h : 显示此帮助菜单"));
  Serial.println(F("-----------------------------------------------------------------------"));
}

void CalibrationCli::printClawTuningLine()
{
  Serial.print(F("TGT="));
  Serial.print(claw::targetAngleDeg(), 1);
  Serial.print(F(" PWM_us="));
  Serial.print(claw::targetPulseWidthUs());
  Serial.print(F(" ST="));
  Serial.print(claw::stateName());
  Serial.print(F(" EL="));
  Serial.println(claw::phaseElapsedMs());
}

void CalibrationCli::applyClawCalAngle(float angle)
{
  clawCurrentAngle_ = constrain(angle, 0.0f, 180.0f);
  claw::setDirectAngle(clawCurrentAngle_);
  Serial.print(F(">> 夹爪(D12) 当前角度: "));
  Serial.print(clawCurrentAngle_, 1);
  Serial.print(F("° (脉宽: "));
  Serial.print(claw::targetPulseWidthUs());
  Serial.println(F(" us)"));
}

void CalibrationCli::handleClawSerialToken(const char *token)
{
  if (strcmp(token, "1") == 0)
  {
    claw::Tuning t = claw::tuning();
    t.openAngle = clawCurrentAngle_;
    claw::setTuning(t);
    claw::setDirectAngle(clawCurrentAngle_);
    Serial.print(F(">> 已保存当前角度 "));
    Serial.print(clawCurrentAngle_, 1);
    Serial.println(F("° 为【张开角 (openAngle)】"));
    printClawTuningParams();
    return;
  }
  if (strcmp(token, "2") == 0)
  {
    claw::Tuning t = claw::tuning();
    t.gripAngle = clawCurrentAngle_;
    claw::setTuning(t);
    claw::setDirectAngle(clawCurrentAngle_);
    Serial.print(F(">> 已保存当前角度 "));
    Serial.print(clawCurrentAngle_, 1);
    Serial.println(F("° 为【闭合角 (gripAngle)】"));
    printClawTuningParams();
    return;
  }

  applyClawCalAngle(atof(token));
}

void CalibrationCli::flushClawSerialBuffer()
{
  if (!clawBuf_.hasData())
    return;
  handleClawSerialToken(clawBuf_.consume());
}

void CalibrationCli::processClawInput(uint32_t now)
{
  while (Serial.available() > 0)
  {
    const char ch = static_cast<char>(Serial.read());
    if ((ch >= '0' && ch <= '9') || ch == '.')
    {
      clawBuf_.append(ch, now);
      continue;
    }

    flushClawSerialBuffer();

    if (ch == '\r' || ch == '\n' || ch == ' ')
      continue;

    if (ch == '+' || ch == '=')
      applyClawCalAngle(clawCurrentAngle_ + 1.0f);
    else if (ch == '-' || ch == '_')
      applyClawCalAngle(clawCurrentAngle_ - 1.0f);
    else if (ch == ']')
      applyClawCalAngle(clawCurrentAngle_ + 5.0f);
    else if (ch == '[')
      applyClawCalAngle(clawCurrentAngle_ - 5.0f);
    else if (ch == 'o' || ch == 'O')
    {
      Serial.println(F(">> 测试【张开角 (openAngle)】"));
      applyClawCalAngle(claw::tuning().openAngle);
    }
    else if (ch == 'c' || ch == 'C')
    {
      Serial.println(F(">> 测试【闭合角 (gripAngle)】"));
      applyClawCalAngle(claw::tuning().gripAngle);
    }
    else if (ch == 'p' || ch == 'P')
      printClawTuningParams();
    else if (ch == 'h' || ch == 'H' || ch == '?')
      printClawCalibrationHelp();
  }

  if (clawBuf_.timedOut(now, SERIAL_FLUSH_TIMEOUT_MS))
    flushClawSerialBuffer();
}

// ============================================================================
// 模式 6：180° 双舵机标定与直接角度控制
// ============================================================================
void CalibrationCli::beginDualServoMode()
{
  const DualServoConfig &cfg = servos_.config();
  currentAngle1_ = cfg.s1Center;
  currentAngle2_ = cfg.s2Up;
  printServoCalibrationHelp();
  printCurrentServoConfig();
}

void CalibrationCli::printCurrentServoConfig() const
{
  const DualServoConfig &cfg = servos_.config();
  Serial.println(F("\n================= 当前舵机标定参数 ================="));
  Serial.print(F("DualServoConfig dualServoCfg = {\n  "));
  Serial.print(cfg.s1Center); Serial.print(F(", "));
  Serial.print(cfg.s1Right);  Serial.print(F(", "));
  Serial.print(cfg.s1Left);   Serial.println(F(",    // 舵机1 (水平 D4): 中位, 向右, 向左"));
  Serial.print(F("  "));
  Serial.print(cfg.s2Up);     Serial.print(F(", "));
  Serial.print(cfg.s2Down);
  Serial.print(F("         // 舵机2 (俯仰 "));
  Serial.print(servos_.servo2PinName());
  Serial.println(F("): 平时抬起仰角(s2Up), 降下/水平角(s2Down)"));
  Serial.println(F("};"));
  Serial.println(F("---------- 复制下方整行替换 car_configs.h 对应车号 ----------"));
  printCarConfigLine();
  Serial.println(F("===================================================="));
}

void CalibrationCli::printServoCalibrationHelp() const
{
  Serial.println(F("\n--- 模式6：180度双舵机(水平+俯仰)标定与直接角度控制 (115200) ---"));
  Serial.print(F("  1 / 2       : 切换当前调节的舵机 (舵机1[水平D4] / 舵机2[俯仰"));
  Serial.print(servos_.servo2PinName());
  Serial.println(F("])"));
  Serial.println(F("  直接发角度   : 如 90 / 160 (控制当前选中舵机转到指定角度)"));
  Serial.println(F("  1:70 / 2:120: 直接指定舵机1或舵机2转动到对应角度"));
  Serial.println(F("  70,120      : 同时指定舵机1与舵机2转动到对应角度(逗号或空格分隔)"));
  Serial.println(F("  + / -       : 当前舵机角度微调 +1° / -1°"));
  Serial.println(F("  ] / [       : 当前舵机角度粗调 +5° / -5°"));
  Serial.println(F("  z           : 舵机1保存【中位】 / 舵机2保存【平时抬起仰角(s2Up)】"));
  Serial.println(F("  x           : 舵机1保存【向右角】 / 舵机2保存【降下水平角(s2Down)】"));
  Serial.println(F("  y           : 舵机1保存【向左角】 / 舵机2保存【降下水平角(s2Down)】"));
  Serial.println(F("  c / r / l   : 测试【初始态(中位+抬起) / 右转降下 / 左转降下】"));
  Serial.println(F("  t           : 完整模拟一次前4点分步动作(S1转->S2降->夹合->松开->S2抬->S1回中)"));
  Serial.println(F("  p / h       : 打印当前参数代码 / 显示此帮助菜单"));
  Serial.println(F("------------------------------------------------------------------"));
}

void CalibrationCli::printDualServoAngles() const
{
  Serial.print(F("当前角度 -> 舵机1(D4): "));
  Serial.print(currentAngle1_);
  Serial.print(F("° | 舵机2("));
  Serial.print(servos_.servo2PinName());
  Serial.print(F("): "));
  Serial.print(currentAngle2_);
  Serial.print(F("° [当前控制: 舵机"));
  Serial.print(activeServo_);
  Serial.println(F("]"));
}

void CalibrationCli::applyDualServoAngles(int a1, int a2)
{
  currentAngle1_ = constrain(a1, 0, 180);
  currentAngle2_ = constrain(a2, 0, 180);
  servos_.writeBoth(currentAngle1_, currentAngle2_);
}

void CalibrationCli::handleDualServoSerialToken(char *token)
{
  size_t len = strlen(token);
  while (len > 0 && token[len - 1] == ' ')
    token[--len] = '\0';
  if (len == 0)
    return;

  if (strcmp(token, "1") == 0)
  {
    activeServo_ = 1;
    Serial.println(F(">> 已选中【舵机 1 (引脚 D4)】"));
    printDualServoAngles();
    return;
  }
  if (strcmp(token, "2") == 0)
  {
    activeServo_ = 2;
    Serial.print(F(">> 已选中【舵机 2 (引脚 "));
    Serial.print(servos_.servo2PinName());
    Serial.println(F(")】"));
    printDualServoAngles();
    return;
  }

  const char *colon = strchr(token, ':');
  if (colon != nullptr && *(colon + 1) != '\0')
  {
    const int id = atoi(token);
    const int ang = atoi(colon + 1);
    if (id == 1)
      applyDualServoAngles(ang, currentAngle2_);
    else if (id == 2)
      applyDualServoAngles(currentAngle1_, ang);
    else
    {
      Serial.println(F(">> 无效舵机编号，仅支持 1 或 2"));
      return;
    }
    printDualServoAngles();
    return;
  }

  const char *sep = strchr(token, ',');
  if (sep == nullptr)
    sep = strchr(token, ' ');
  if (sep != nullptr && *(sep + 1) != '\0')
  {
    applyDualServoAngles(atoi(token), atoi(sep + 1));
    printDualServoAngles();
    return;
  }

  const int ang = atoi(token);
  if (activeServo_ == 1)
    applyDualServoAngles(ang, currentAngle2_);
  else
    applyDualServoAngles(currentAngle1_, ang);
  printDualServoAngles();
}

void CalibrationCli::flushDualServoSerialBuffer()
{
  if (!servoBuf_.hasData())
    return;
  handleDualServoSerialToken(servoBuf_.consume());
}

void CalibrationCli::handleDualServoSingleCommand(char cmd)
{
  DualServoConfig &cfg = servos_.mutableConfig();

  if (cmd == '+' || cmd == '=')
  {
    if (activeServo_ == 1) applyDualServoAngles(currentAngle1_ + 1, currentAngle2_);
    else                   applyDualServoAngles(currentAngle1_, currentAngle2_ + 1);
  }
  else if (cmd == '-' || cmd == '_')
  {
    if (activeServo_ == 1) applyDualServoAngles(currentAngle1_ - 1, currentAngle2_);
    else                   applyDualServoAngles(currentAngle1_, currentAngle2_ - 1);
  }
  else if (cmd == ']')
  {
    if (activeServo_ == 1) applyDualServoAngles(currentAngle1_ + 5, currentAngle2_);
    else                   applyDualServoAngles(currentAngle1_, currentAngle2_ + 5);
  }
  else if (cmd == '[')
  {
    if (activeServo_ == 1) applyDualServoAngles(currentAngle1_ - 5, currentAngle2_);
    else                   applyDualServoAngles(currentAngle1_, currentAngle2_ - 5);
  }
  else if (cmd == 'z' || cmd == 'Z')
  {
    if (activeServo_ == 1)
    {
      cfg.s1Center = currentAngle1_;
      Serial.println(F(">> 已更新舵机1【中位角度 (s1Center)】！"));
    }
    else
    {
      cfg.s2Up = currentAngle2_;
      Serial.println(F(">> 已更新舵机2【平时抬起仰角 (s2Up)】！"));
    }
    printCurrentServoConfig();
    return;
  }
  else if (cmd == 'x' || cmd == 'X')
  {
    if (activeServo_ == 1)
    {
      cfg.s1Right = currentAngle1_;
      Serial.println(F(">> 已更新舵机1【向右角度 (s1Right)】！"));
    }
    else
    {
      cfg.s2Down = currentAngle2_;
      Serial.println(F(">> 已更新舵机2【降下/水平角 (s2Down)】！"));
    }
    printCurrentServoConfig();
    return;
  }
  else if (cmd == 'y' || cmd == 'Y')
  {
    if (activeServo_ == 1)
    {
      cfg.s1Left = currentAngle1_;
      Serial.println(F(">> 已更新舵机1【向左角度 (s1Left)】！"));
    }
    else
    {
      cfg.s2Down = currentAngle2_;
      Serial.println(F(">> 已更新舵机2【降下/水平角 (s2Down)】！"));
    }
    printCurrentServoConfig();
    return;
  }
  else if (cmd == 'c' || cmd == 'C')
  {
    applyDualServoAngles(cfg.s1Center, cfg.s2Up);
    Serial.println(F(">> 已回到【初始姿态】(舵机1中位 + 舵机2抬起仰角)"));
  }
  else if (cmd == 'r' || cmd == 'R')
  {
    applyDualServoAngles(cfg.s1Right, cfg.s2Down);
    Serial.println(F(">> 测试【右转并降下】姿态 (S1->向右, S2->降下角)"));
  }
  else if (cmd == 'l' || cmd == 'L')
  {
    applyDualServoAngles(cfg.s1Left, cfg.s2Down);
    Serial.println(F(">> 测试【左转并降下】姿态 (S1->向左, S2->降下角)"));
  }
  else if (cmd == 't' || cmd == 'T')
  {
    Serial.println(F(">> 模拟暂停点动作: 1.舵机1向右转动(舵机2保持仰角)..."));
    applyDualServoAngles(cfg.s1Right, cfg.s2Up);
    servos_.delayWithServos(SERVO_ROTATE_WAIT_MS);

    Serial.println(F(">> 2.舵机2俯仰降低到标定值..."));
    applyDualServoAngles(cfg.s1Right, cfg.s2Down);
    servos_.delayWithServos(SERVO_PITCH_WAIT_MS);

    Serial.println(F(">> 3.夹爪闭合夹取中..."));
    if (claw::pulseCalibrated())
      claw::holdClosed();
    servos_.delayWithServos(PAUSE_GRIP_CLOSE_MS);

    Serial.println(F(">> 4.夹爪松开中..."));
    claw::openAndCancel();
    servos_.delayWithServos(PAUSE_GRIP_HOLD_MS);

    Serial.println(F(">> 5.舵机2先抬起恢复仰角..."));
    applyDualServoAngles(cfg.s1Right, cfg.s2Up);
    servos_.delayWithServos(SERVO_PITCH_WAIT_MS);

    Serial.println(F(">> 6.舵机1转回水平中位..."));
    applyDualServoAngles(cfg.s1Center, cfg.s2Up);
    servos_.delayWithServos(SERVO_ROTATE_WAIT_MS);

    Serial.println(F(">> 模拟完成！恢复初始行驶姿态。"));
    return;
  }
  else if (cmd == 'p' || cmd == 'P')
  {
    printCurrentServoConfig();
    return;
  }
  else if (cmd == 'h' || cmd == 'H' || cmd == '?')
  {
    printServoCalibrationHelp();
    return;
  }
  else
    return;

  printDualServoAngles();
}

void CalibrationCli::processDualServoInput(uint32_t now)
{
  while (Serial.available() > 0)
  {
    const char ch = static_cast<char>(Serial.read());
    const bool isTokenChar = (ch >= '0' && ch <= '9') || ch == ':' || ch == ',' ||
                             (ch == ' ' && servoBuf_.hasData());
    if (isTokenChar)
    {
      servoBuf_.append(ch, now);
      continue;
    }

    flushDualServoSerialBuffer();

    if (ch == '\r' || ch == '\n' || ch == ' ')
      continue;

    handleDualServoSingleCommand(ch);
  }

  if (servoBuf_.timedOut(now, SERIAL_FLUSH_TIMEOUT_MS))
    flushDualServoSerialBuffer();
}
