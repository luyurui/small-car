#include "motor_drive.h"

MotorDrive::MotorDrive(const MotorDriveConfig &config)
    : config_(config), lastLeftPwm_(0), lastRightPwm_(0)
{
}

void MotorDrive::begin()
{
  pinMode(config_.pinLIn1, OUTPUT);
  pinMode(config_.pinLIn2, OUTPUT);
  pinMode(config_.pinRIn1, OUTPUT);
  pinMode(config_.pinRIn2, OUTPUT);
  stop();
}

bool MotorDrive::isPwmPin(uint8_t pin)
{
  return pin == 3 || pin == 5 || pin == 6 || pin == 9 || pin == 10 || pin == 11;
}

void MotorDrive::writeDuty(uint8_t pin, int duty)
{
  if (duty <= 0)
  {
    digitalWrite(pin, LOW);
    return;
  }
  if (isPwmPin(pin))
    analogWrite(pin, duty);
  else
    digitalWrite(pin, HIGH);
}

void MotorDrive::writeMotor(uint8_t in1, uint8_t in2, int command, bool isLeft, int pwmTrim)
{
  command = command < -config_.driveMaxPwm
                ? -config_.driveMaxPwm
                : (command > config_.driveMaxPwm ? config_.driveMaxPwm : command);

  int duty = command < 0 ? -command : command;
  if (duty != 0)
  {
    if (duty < config_.minPwm)
      duty = config_.minPwm;
    duty += pwmTrim;
    if (duty > config_.maxPwm)
      duty = config_.maxPwm;
  }

  // 先撤掉输出。
  writeDuty(in1, 0);
  writeDuty(in2, 0);

  if (duty == 0)
  {
    if (isLeft)
      lastLeftPwm_ = 0;
    else
      lastRightPwm_ = 0;
    return;
  }

  if (isLeft)
  {
    if (command > 0)
    {
      // 左前进：IN1=LOW，IN2=PWM
      writeDuty(in1, 0);
      writeDuty(in2, duty);
    }
    else
    {
      // 左后退：IN1=HIGH，IN2=LOW
      writeDuty(in1, duty);
      writeDuty(in2, 0);
    }
  }
  else
  {
    if (command > 0)
    {
      // 右前进：IN1=PWM，IN2=LOW
      writeDuty(in1, duty);
      writeDuty(in2, 0);
    }
    else
    {
      // 右后退：IN1=LOW，IN2=HIGH
      writeDuty(in1, 0);
      writeDuty(in2, duty);
    }
  }

  const int signedDuty = command < 0 ? -duty : duty;
  if (isLeft)
    lastLeftPwm_ = signedDuty;
  else
    lastRightPwm_ = signedDuty;
}

void MotorDrive::setDrive(int left, int right)
{
  writeMotor(config_.pinLIn1, config_.pinLIn2, left, true, config_.leftTrim);
  writeMotor(config_.pinRIn1, config_.pinRIn2, right, false, config_.rightTrim);
}

void MotorDrive::stop()
{
  setDrive(0, 0);
}
