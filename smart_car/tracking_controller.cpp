#include "tracking_controller.h"

#include <math.h>
#include "app_config.h"
#include "claw.h"

namespace
{
struct LineMaskInfo
{
  uint8_t blackCount;
  int8_t span; // 最高黑位 - 最低黑位；全白时为 -1
};

LineMaskInfo analyzeMask(uint8_t mask)
{
  LineMaskInfo info = {0, -1};
  int8_t lowest = -1;
  int8_t highest = -1;
  for (uint8_t i = 0; i < LINE_SENSOR4_COUNT; ++i)
  {
    if (((mask >> i) & 1U) == 0)
      continue;
    ++info.blackCount;
    if (lowest < 0)
      lowest = static_cast<int8_t>(i);
    highest = static_cast<int8_t>(i);
  }
  if (lowest >= 0)
    info.span = static_cast<int8_t>(highest - lowest);
  return info;
}

bool isCrossLine(uint8_t mask)
{
  const LineMaskInfo info = analyzeMask(mask);
  if (info.blackCount >= CROSS_LINE_MIN_BLACK_COUNT)
    return true;
  return info.blackCount >= 2 && info.span >= 2;
}

uint8_t popCount32(uint32_t value)
{
  uint8_t count = 0;
  while (value != 0)
  {
    value &= value - 1UL;
    ++count;
  }
  return count;
}

float limitFloat(float value, float low, float high)
{
  return value < low ? low : (value > high ? high : value);
}

bool isOrdinaryLine(const LineSensor4Data &line)
{
  uint8_t mask = line.digitalMask;
  if (!line.lineDetected || line.signalSum == 0 || mask == 0 || mask > LINE_SENSOR4_ALL_BLACK)
    return false;
  while ((mask & 1U) == 0)
    mask >>= 1;
  // 四路下仅单路或相邻双路为普通线（0001/0010/0100/1000/0110/0011/1100），与 isCrossLine 严格互斥
  return mask == 1 || mask == 3;
}
} // namespace

const __FlashStringHelper *trackingStateName(TrackingState state)
{
  switch (state)
  {
  case TrackingState::Following:  return F("Following");
  case TrackingState::CrossStop:  return F("CrossStop");
  case TrackingState::WaitClaw:   return F("WaitClaw");
  case TrackingState::ScanFollow: return F("ScanFollow");
  case TrackingState::PlaceTurn:  return F("PlaceTurn");
  case TrackingState::Finished:   return F("Finished");
  case TrackingState::Search:     return F("Search");
  }
  return F("Unknown");
}

TrackingController::TrackingController(MotorDrive &motors,
                                       DualServoController &servos,
                                       LineSensor4 &lineSensor,
                                       UltrasonicSensor &ultrasonic,
                                       int basePwm,
                                       int sharpOuterPwm)
    : motors_(motors),
      servos_(servos),
      lineSensor_(lineSensor),
      ultrasonic_(ultrasonic),
      basePwm_(basePwm),
      sharpOuterPwm_(sharpOuterPwm),
      state_(TrackingState::Following),
      pausePointCount_(0),
      debugControlEnabled_(false),
      stateStartedAt_(0),
      lastLineSeenAt_(0)
{
}

void TrackingController::followLine(float position, uint32_t now, int basePwm)
{
  position *= STEERING_SIGN;
  const float magnitude = fabsf(position);
  const int direction = position < 0.0f ? -1 : 1;
  if (magnitude > POSITION_DEADBAND)
  {
    search_.lastTrackingDirection = direction;
    search_.lastKnownPosition = position;
  }

  if (magnitude >= SHARP_ENTER_POSITION)
  {
    if (steering_.sharpDirection != direction)
    {
      steering_.sharpDirection = direction;
      steering_.sharpStartedAt = now;
    }
  }
  else if (magnitude <= SHARP_EXIT_POSITION || direction != steering_.sharpDirection)
    steering_.sharpDirection = 0;

  if (steering_.sharpDirection != 0 && now - steering_.sharpStartedAt >= SHARP_CONFIRM_MS)
  {
    steering_.ready = false;
    steering_.filteredPositionRate = 0.0f;
    if (steering_.sharpDirection < 0)
      motors_.setDrive(0, sharpOuterPwm_);
    else
      motors_.setDrive(sharpOuterPwm_, 0);
    return;
  }

  float rate = 0.0f;
  const uint32_t elapsed = now - steering_.previousTrackingAt;
  if (steering_.ready && elapsed != 0 && elapsed <= 100)
    rate = limitFloat((position - steering_.previousPosition) * 1000.0f / elapsed,
                      -MAX_POSITION_RATE, MAX_POSITION_RATE);
  else
    steering_.filteredPositionRate = 0.0f;

  steering_.filteredPositionRate += DERIVATIVE_FILTER * (rate - steering_.filteredPositionRate);
  steering_.previousPosition = position;
  steering_.previousTrackingAt = now;
  steering_.ready = true;

  const float error = magnitude <= POSITION_DEADBAND ? 0.0f : position;
  const float steering = limitFloat(POSITION_KP * error + POSITION_KD * steering_.filteredPositionRate,
                                    -MAX_STEERING_PWM, MAX_STEERING_PWM);
  const float base = basePwm - CURVE_REDUCTION_PWM * magnitude;

  const int left = static_cast<int>(lroundf(limitFloat(base + steering,
                                                       MOTOR_MIN_PWM, DRIVE_MAX_PWM)));
  const int right = static_cast<int>(lroundf(limitFloat(base - steering,
                                                        MOTOR_MIN_PWM, DRIVE_MAX_PWM)));
  motors_.setDrive(left, right);
}

void TrackingController::driveThroughCross()
{
  motors_.setDrive(CROSS_PASS_PWM, CROSS_PASS_PWM);
}

void TrackingController::enterSearch(uint32_t now)
{
  state_ = TrackingState::Search;
  stateStartedAt_ = now;
  search_.sweepStartedAt = now;
  search_.confirmStartedAt = 0;
  cross_.clearPending = false;
  cross_.lastFollowTickAt = 0;

  if (search_.lastKnownPosition < -POSITION_DEADBAND)
    search_.direction = -1;
  else if (search_.lastKnownPosition > POSITION_DEADBAND)
    search_.direction = +1;
  else
    search_.direction = search_.lastTrackingDirection;

  search_.phase = 0;
  search_.phaseStartedAt = now;
  search_.backCount = 0;

  steering_.reset();
  motors_.stop();
}

void TrackingController::startScanFollow(uint32_t now)
{
  motors_.stop();
  grab_.moveStartedAt = now;
  grab_.waitingRelease = false;
  steering_.reset();
  state_ = TrackingState::ScanFollow;
  stateStartedAt_ = now;
  Serial.print(F("SCAN follow "));
  Serial.print(static_cast<unsigned long>(SCAN_FOLLOW_MS));
  Serial.println(F(" ms"));
}

void TrackingController::startFinalGrip(uint32_t now)
{
  servos_.release();
  claw::openAndCancel();
  startScanFollow(now);
}

void TrackingController::resetDebugControl(uint32_t now, uint8_t debugMode)
{
  motors_.stop();
  claw::openAndCancel();
  if (debugMode != 3 && debugMode != 4)
  {
    servos_.attach();
    const DualServoConfig &cfg = servos_.config();
    servos_.writeBoth(cfg.s1Center, cfg.s2Up);
  }
  state_ = TrackingState::Following;
  pausePointCount_ = 0;
  pause_.reset();
  cross_.reset();
  search_.reset();
  grab_.reset();
  usState_.reset();
  steering_.reset();
  lastLineSeenAt_ = stateStartedAt_ = now;
  lineSensor_.begin();
  ultrasonic_.reset();
}

void TrackingController::updateUltrasonicGuard(const UltrasonicData &us)
{
  usState_.lastDistCm = us.valid ? us.filteredCm : -1.0f;
  const bool obstacleNow = ultrasonic_.isObstacleWithin(ULTRASONIC_OBSTACLE_CM);
  if (obstacleNow != usState_.obstacleActive)
  {
    usState_.obstacleActive = obstacleNow;
    if (usState_.obstacleActive)
    {
      Serial.print(F("US_GUARD obstacle detected dist="));
      Serial.print(us.filteredCm, 1);
      Serial.println(F(" cm"));
    }
    else
    {
      Serial.println(F("US_GUARD path clear"));
    }
  }
}

void TrackingController::evaluateUltrasonicGripAssist(const UltrasonicData &us)
{
  usState_.lastDistCm = us.valid ? us.filteredCm : -1.0f;
  const bool targetInZone =
      ultrasonic_.isTargetWithin(ULTRASONIC_GRIP_MIN_CM, ULTRASONIC_GRIP_MAX_CM);
  if (targetInZone != usState_.targetReady)
  {
    usState_.targetReady = targetInZone;
    if (usState_.targetReady)
    {
      Serial.print(F("US_GRIP target in range dist="));
      Serial.print(us.filteredCm, 1);
      Serial.println(F(" cm"));
    }
    else
    {
      Serial.println(F("US_GRIP target out of range"));
    }
  }
}

void TrackingController::handleDebugControlCommand(char command, uint32_t now, uint8_t debugMode)
{
  if (command != 'j' && command != 'k')
    return;

  const bool grabbing = state_ == TrackingState::WaitClaw ||
                        state_ == TrackingState::ScanFollow ||
                        state_ == TrackingState::PlaceTurn ||
                        state_ == TrackingState::Finished;
  const bool cancel = debugControlEnabled_ && (command == 'j' || grabbing);
  resetDebugControl(now, debugMode);
  debugControlEnabled_ = !cancel;
  if (cancel)
    Serial.println(F("CONTROL off, claw open"));
  else if (command == 'k')
  {
    pausePointCount_ = FINAL_PAUSE_POINT;
    startFinalGrip(now);
    Serial.println(F("CONTROL fifth-point grip on"));
  }
  else
    Serial.println(F("CONTROL following on, count=0"));
}

void TrackingController::update(const LineSensor4Data &line, uint32_t now)
{
  const bool crossDetected = isCrossLine(line.digitalMask);
  const bool ordinary = isOrdinaryLine(line);

  if (line.lineDetected)
    lastLineSeenAt_ = now;

  switch (state_)
  {
  case TrackingState::Following:
    stepFollowing(line, crossDetected, ordinary, now);
    return;
  case TrackingState::CrossStop:
    stepCrossStop(now);
    return;
  case TrackingState::WaitClaw:
    stepWaitClaw(now);
    return;
  case TrackingState::ScanFollow:
    stepScanFollow(line, now);
    return;
  case TrackingState::PlaceTurn:
    stepPlaceTurn(now);
    return;
  case TrackingState::Finished:
    motors_.stop();
    return;
  case TrackingState::Search:
    stepSearch(line, ordinary, now);
    return;
  }
}

void TrackingController::stepFollowing(const LineSensor4Data &line,
                                       bool crossDetected,
                                       bool ordinary,
                                       uint32_t now)
{
  const bool anyLine = line.lineDetected;
  updateUltrasonicGuard(ultrasonic_.data());

  if (cross_.hasConfirmed && cross_.cooldownFollowMs < CROSS_LINE_COOLDOWN_MS)
  {
    if (anyLine)
    {
      if (cross_.lastFollowTickAt != 0)
      {
        const uint32_t dt = now - cross_.lastFollowTickAt;
        if (dt <= 100)
          cross_.cooldownFollowMs += dt;
      }
      cross_.lastFollowTickAt = now;
    }
    else
    {
      cross_.lastFollowTickAt = 0;
    }
  }

  const bool crossCoolingDown = cross_.hasConfirmed &&
                                cross_.cooldownFollowMs < CROSS_LINE_COOLDOWN_MS;
  if (crossCoolingDown)
  {
    cross_.armed = false;
    cross_.clearPending = false;
  }

  if (!crossCoolingDown && !cross_.armed && ordinary && !crossDetected)
  {
    if (!cross_.clearPending)
    {
      cross_.clearPending = true;
      cross_.clearStartedAt = now;
    }
    if (now - cross_.clearStartedAt >= CROSS_LINE_CLEAR_MS)
    {
      cross_.armed = true;
      cross_.clearPending = false;
      cross_.hitHistory = 0;
    }
  }
  else
  {
    cross_.clearPending = false;
  }

  if (ordinary && !crossDetected)
    search_.lastKnownPosition = line.position * STEERING_SIGN;

  if (cross_.armed)
  {
    cross_.hitHistory = ((cross_.hitHistory << 1) | (crossDetected ? 1UL : 0UL)) &
                        CROSS_HIT_WINDOW_MASK;

    if (popCount32(cross_.hitHistory) >= CROSS_HIT_REQUIRED_FRAMES)
    {
      cross_.armed = false;
      cross_.clearPending = false;
      cross_.hitHistory = 0;

      if (search_.backedUpDuringSearch)
      {
        search_.backedUpDuringSearch = false;
        Serial.print(F("PAUSE_POINT_IGNORED (after backup search) count="));
        Serial.print(pausePointCount_);
        Serial.print(F(" MASK="));
        Serial.println(line.digitalMask, HEX);

        followLine(line.position, now, basePwm_);
        return;
      }

      cross_.hasConfirmed = true;
      if (pausePointCount_ < FINAL_PAUSE_POINT)
        ++pausePointCount_;
      Serial.print(F("PAUSE_POINT_CONFIRMED count="));
      Serial.print(pausePointCount_);
      Serial.print(F(" MASK="));
      Serial.println(line.digitalMask, HEX);
      state_ = TrackingState::CrossStop;
      stateStartedAt_ = now;
      pause_.reset();
      steering_.reset();
      motors_.stop();
      return;
    }

    if (crossDetected)
    {
      driveThroughCross();
      return;
    }
  }
  else
  {
    cross_.hitHistory = 0;
  }

  if (anyLine)
  {
    followLine(line.position, now, basePwm_);
    return;
  }

  if (now - lastLineSeenAt_ >= LOST_CONFIRM_MS)
    enterSearch(now);
  else if (fabsf(line.position) > POSITION_DEADBAND)
    // 偏离后进入内外探头大间距盲区：延续上次记忆方向转向滑过盲区
    followLine(line.position, now, basePwm_);
  else
    // 居中突发全白：停车等待确认，超时再进入 Search
    motors_.stop();
}

void TrackingController::runPausePointSequence(uint32_t elapsed, bool skipPitchUpAfterPoint4)
{
  const DualServoConfig &cfg = servos_.config();
  const unsigned long tPitchDown  = SERVO_ROTATE_WAIT_MS;
  const unsigned long tGripClose  = tPitchDown + SERVO_PITCH_WAIT_MS;
  const unsigned long tGripOpen   = tGripClose + PAUSE_GRIP_CLOSE_MS;
  const unsigned long tPitchUp    = tGripOpen + PAUSE_GRIP_HOLD_MS;
  const unsigned long tRotateBack =
      skipPitchUpAfterPoint4 ? tPitchUp : (tPitchUp + SERVO_PITCH_WAIT_MS);

  // 1. 舵机1先水平转向目标方向（点1、3向右，点2、4向左），舵机2保持抬起仰角
  if (!pause_.servoTurnStarted)
  {
    pause_.servoTurnStarted = true;
    if (pausePointCount_ % 2 == 1)
    {
      servos_.writeServo1(cfg.s1Right);
      Serial.print(F("PAUSE_SERVO Point "));
      Serial.print(pausePointCount_);
      Serial.println(F(" -> 1.S1 RIGHT"));
    }
    else
    {
      servos_.writeServo1(cfg.s1Left);
      Serial.print(F("PAUSE_SERVO Point "));
      Serial.print(pausePointCount_);
      Serial.println(F(" -> 1.S1 LEFT"));
    }
  }

  // 2. 舵机1到位后，舵机2仰角降低到标定值
  if (!pause_.servoPitchDown && elapsed >= tPitchDown)
  {
    pause_.servoPitchDown = true;
    servos_.writeServo2(cfg.s2Down);
    Serial.println(F(" -> 2.S2 PITCH DOWN"));
  }

  // 3. 俯仰到位后，夹爪闭合夹住
  if (!pause_.gripStarted && elapsed >= tGripClose)
  {
    pause_.gripStarted = true;
    if (claw::pulseCalibrated())
    {
      claw::holdClosed();
      Serial.println(F(" -> 3.CLAW CLOSE"));
    }
    else
      Serial.println(F(" -> 3.CLAW skipped: pulse calibration missing"));
  }

  // 4. 夹紧保持后，夹爪松开
  if (!pause_.gripReleased && elapsed >= tGripOpen)
  {
    pause_.gripReleased = true;
    claw::openAndCancel();
    Serial.println(F(" -> 4.CLAW OPEN"));
  }

  // 5. 松开到位后，舵机2先抬起恢复仰角（若开启 KEEP_LEVEL_AFTER_POINT4，第4点保持平放）
  if (!pause_.servoPitchUp && elapsed >= tPitchUp)
  {
    pause_.servoPitchUp = true;
    if (!skipPitchUpAfterPoint4)
    {
      servos_.writeServo2(cfg.s2Up);
      Serial.println(F(" -> 5.S2 PITCH UP"));
    }
    else
    {
      Serial.println(F(" -> 5.S2 KEEP LEVEL (skip pitch up after point 4)"));
    }
  }

  // 6. 舵机2抬起后（或第4点保持平放时），舵机1转回水平中位
  if (!pause_.servoResetDone && elapsed >= tRotateBack)
  {
    pause_.servoResetDone = true;
    servos_.writeServo1(cfg.s1Center);
    Serial.println(F(" -> 6.S1 RESET CENTER"));
  }
}

void TrackingController::stepCrossStop(uint32_t now)
{
  motors_.stop();
  const uint32_t elapsed = now - stateStartedAt_;
  const bool skipPitchUpAfterPoint4 =
      KEEP_LEVEL_AFTER_POINT4 && (pausePointCount_ == FINAL_PAUSE_POINT - 1);
  unsigned long requiredWaitMs = CROSS_STOP_WAIT_MS;

  if (pausePointCount_ >= 1 && pausePointCount_ < FINAL_PAUSE_POINT)
  {
    const unsigned long tPitchUp =
        SERVO_ROTATE_WAIT_MS + SERVO_PITCH_WAIT_MS + PAUSE_GRIP_CLOSE_MS + PAUSE_GRIP_HOLD_MS;
    const unsigned long tRotateBack =
        skipPitchUpAfterPoint4 ? tPitchUp : (tPitchUp + SERVO_PITCH_WAIT_MS);
    requiredWaitMs = tRotateBack + SERVO_ROTATE_WAIT_MS;

    runPausePointSequence(elapsed, skipPitchUpAfterPoint4);
  }
  else if (pausePointCount_ >= FINAL_PAUSE_POINT)
  {
    servos_.release();
  }

  if (elapsed >= requiredWaitMs &&
      (pausePointCount_ >= FINAL_PAUSE_POINT || pause_.servoResetDone))
  {
    if (pausePointCount_ >= FINAL_PAUSE_POINT)
    {
      Serial.println(F("GRIP_TRIGGER pausePoint=5"));
      startFinalGrip(now);
      return;
    }

    if (pausePointCount_ >= FINAL_PAUSE_POINT - 1)
      servos_.release();

    state_ = TrackingState::Following;
    stateStartedAt_ = now;
    cross_.cooldownFollowMs = 0;
    cross_.lastFollowTickAt = now;
    cross_.armed = false;
    cross_.clearPending = false;
    search_.backedUpDuringSearch = false;
    steering_.reset();
  }
}

void TrackingController::stepWaitClaw(uint32_t now)
{
  motors_.stop();
  evaluateUltrasonicGripAssist(ultrasonic_.data());
  if (claw::isHolding())
  {
    Serial.println(F("CLAW_HELD turn right, then release"));
    stateStartedAt_ = now;
    state_ = TrackingState::PlaceTurn;
    return;
  }
  if (claw::state() == claw::State::Idle)
  {
    if (!grab_.waitingRelease)
    {
      grab_.waitingRelease = true;
      grab_.releaseStartedAt = now;
      return;
    }
    if (now - grab_.releaseStartedAt >= GRAB_RELEASE_MS)
      startScanFollow(now);
  }
}

void TrackingController::stepScanFollow(const LineSensor4Data &line, uint32_t now)
{
  evaluateUltrasonicGripAssist(ultrasonic_.data());
  if (now - grab_.moveStartedAt < SCAN_FOLLOW_MS && line.lineDetected)
  {
    followLine(line.position, now, basePwm_);
    return;
  }
  motors_.stop();
  steering_.reset();
  if (!claw::startGrip(now))
    claw::openAndCancel();
  state_ = TrackingState::WaitClaw;
  stateStartedAt_ = now;
}

void TrackingController::stepPlaceTurn(uint32_t now)
{
  const uint32_t elapsed = now - stateStartedAt_;
  if (elapsed < PLACE_TURN_MS)
  {
    motors_.setDrive(PLACE_TURN_PWM, 0);
    return;
  }
  if (elapsed < PLACE_TURN_MS + PLACE_FORWARD_MS)
  {
    motors_.setDrive(basePwm_, basePwm_);
    return;
  }
  motors_.stop();
  claw::openAndCancel();
  Serial.println(F("CLAW_RELEASED after right turn and forward"));
  state_ = TrackingState::Finished;
  stateStartedAt_ = now;
}

void TrackingController::stepSearch(const LineSensor4Data &line, bool ordinary, uint32_t now)
{
  if (ordinary)
  {
    if (search_.confirmStartedAt == 0)
    {
      search_.confirmStartedAt = now;
      motors_.stop();
      return;
    }
    if (now - search_.confirmStartedAt >= SEARCH_CONFIRM_MS)
    {
      state_ = TrackingState::Following;
      stateStartedAt_ = now;
      cross_.lastFollowTickAt = now;
      cross_.armed = false;
      cross_.clearPending = false;
      search_.confirmStartedAt = 0;
      search_.phase = 0;
      search_.backCount = 0;
      // 保留 backedUpDuringSearch 留给回到 Following 后的下一次横线判断使用
      steering_.reset();
      followLine(line.position, now, basePwm_);
      return;
    }
    motors_.stop();
    return;
  }
  search_.confirmStartedAt = 0;

  if (search_.phase == 0)
  {
    if (line.lineDetected && line.signalSum > 0)
    {
      const float signedPosition = line.position * STEERING_SIGN;
      int dir;
      if (fabsf(signedPosition) > POSITION_DEADBAND)
        dir = (signedPosition < 0.0f) ? -1 : +1;
      else
        dir = search_.direction;

      search_.direction = dir;
      search_.lastTrackingDirection = dir;

      const uint32_t elapsed = now - stateStartedAt_;
      const int pwm = (elapsed > SEARCH_SLOWDOWN_MS) ? SEARCH_SLOW_PWM : SEARCH_TURN_PWM;
      motors_.setDrive(dir * pwm, -dir * pwm);
      search_.phaseStartedAt = now;
      return;
    }

    const uint32_t elapsed = now - stateStartedAt_;
    const int pwm = (elapsed > SEARCH_SLOWDOWN_MS) ? SEARCH_SLOW_PWM : SEARCH_SWEEP_PWM;

    if (now - search_.sweepStartedAt >= SEARCH_SWEEP_MS)
    {
      search_.sweepStartedAt = now;
      search_.direction = -search_.direction;
    }
    motors_.setDrive(search_.direction * pwm, -search_.direction * pwm);

    if (now - search_.phaseStartedAt >= SEARCH_SCAN_PHASE_MS)
    {
      search_.phase = 1;
      search_.backedUpDuringSearch = true;
      search_.phaseStartedAt = now;
      motors_.stop();
    }
    return;
  }

  // search_.phase == 1（后退搜索阶段）
  search_.backedUpDuringSearch = true;

  if (line.lineDetected && line.signalSum > 0)
  {
    search_.phase = 0;
    search_.phaseStartedAt = now;
    search_.sweepStartedAt = now;
    motors_.stop();
    return;
  }

  motors_.setDrive(-SEARCH_BACK_PWM, -SEARCH_BACK_PWM);

  if (now - search_.phaseStartedAt >= SEARCH_BACK_MS)
  {
    search_.phase = 0;
    search_.phaseStartedAt = now;
    search_.sweepStartedAt = now;
    search_.backCount++;
    search_.direction = -search_.direction;
  }
}
