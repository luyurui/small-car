#pragma once

#include <Arduino.h>
#include "app_config.h"
#include "dual_servo.h"
#include "line_sensor4.h"
#include "motor_drive.h"
#include "ultrasonic.h"

enum class TrackingState : uint8_t
{
  Following,
  CrossStop,
  WaitClaw,   // 停下夹一次，并决定下一步寻物动作
  ScanFollow, // 夹取失败后沿循迹线前进
  PlaceTurn,  // 夹住后向右转，前进一小段，再张开放下物块
  Finished,
  Search
};

const __FlashStringHelper *trackingStateName(TrackingState state);

class TrackingController
{
public:
  TrackingController(MotorDrive &motors,
                     DualServoController &servos,
                     LineSensor4 &lineSensor,
                     UltrasonicSensor &ultrasonic,
                     int basePwm,
                     int sharpOuterPwm);

  void update(const LineSensor4Data &line, uint32_t now);
  void handleDebugControlCommand(char command, uint32_t now, uint8_t debugMode);

  TrackingState state() const { return state_; }
  uint8_t searchPhase() const { return search_.phase; }
  bool debugControlEnabled() const { return debugControlEnabled_; }

private:
  struct SteeringState
  {
    int sharpDirection = 0;
    uint32_t sharpStartedAt = 0;
    float previousPosition = 0.0f;
    float filteredPositionRate = 0.0f;
    uint32_t previousTrackingAt = 0;
    bool ready = false;

    void reset()
    {
      ready = false;
      filteredPositionRate = 0.0f;
      sharpDirection = 0;
      sharpStartedAt = 0;
    }
  };

  struct CrossLineState
  {
    uint32_t hitHistory = 0;
    uint8_t recentMasks[CROSS_MERGE_WINDOW_FRAMES] = {};
    uint8_t recentMaskIndex = 0;
    bool armed = false;
    bool hasConfirmed = false;
    uint32_t cooldownFollowMs = 0;
    uint32_t lastFollowTickAt = 0;
    bool clearPending = false;
    uint32_t clearStartedAt = 0;
    bool exitGuardActive = false;
    uint32_t exitGuardUntil = 0;

    void clearDetectionHistory()
    {
      hitHistory = 0;
      for (uint8_t i = 0; i < CROSS_MERGE_WINDOW_FRAMES; ++i)
        recentMasks[i] = 0;
      recentMaskIndex = 0;
    }

    uint8_t pushAndMergeMask(uint8_t mask)
    {
      recentMasks[recentMaskIndex] = mask;
      recentMaskIndex = static_cast<uint8_t>((recentMaskIndex + 1U) % CROSS_MERGE_WINDOW_FRAMES);
      uint8_t merged = 0;
      for (uint8_t i = 0; i < CROSS_MERGE_WINDOW_FRAMES; ++i)
        merged |= recentMasks[i];
      return merged;
    }

    void reset()
    {
      clearDetectionHistory();
      armed = false;
      hasConfirmed = false;
      cooldownFollowMs = 0;
      lastFollowTickAt = 0;
      clearPending = false;
      clearStartedAt = 0;
      exitGuardActive = false;
      exitGuardUntil = 0;
    }
  };

  struct PauseActionState
  {
    bool gripStarted = false;
    bool gripReleased = false;
    bool servoTurnStarted = false;
    bool servoPitchDown = false;
    bool servoPitchUp = false;
    bool servoResetDone = false;

    void reset()
    {
      gripStarted = false;
      gripReleased = false;
      servoTurnStarted = false;
      servoPitchDown = false;
      servoPitchUp = false;
      servoResetDone = false;
    }
  };

  struct SearchState
  {
    int direction = -1;
    int lastTrackingDirection = -1;
    float lastKnownPosition = 0.0f;
    uint32_t confirmStartedAt = 0;
    uint32_t sweepStartedAt = 0;
    uint8_t phase = 0;
    uint32_t phaseStartedAt = 0;
    uint8_t backCount = 0;
    bool backedUpDuringSearch = false;
    uint32_t backedUpAt = 0;
    bool shortFirstSweep = false;

    void reset()
    {
      direction = -1;
      lastTrackingDirection = -1;
      lastKnownPosition = 0.0f;
      confirmStartedAt = 0;
      sweepStartedAt = 0;
      phase = 0;
      phaseStartedAt = 0;
      backCount = 0;
      backedUpDuringSearch = false;
      backedUpAt = 0;
      shortFirstSweep = false;
    }
  };

  struct GrabState
  {
    uint32_t moveStartedAt = 0;
    uint32_t releaseStartedAt = 0;
    bool waitingRelease = false;

    void reset()
    {
      moveStartedAt = 0;
      releaseStartedAt = 0;
      waitingRelease = false;
    }
  };

  struct UltrasonicState
  {
    bool obstacleActive = false;
    bool targetReady = false;
    float lastDistCm = -1.0f;

    void reset()
    {
      obstacleActive = false;
      targetReady = false;
      lastDistCm = -1.0f;
    }
  };

  // 各状态处理函数
  void stepFollowing(const LineSensor4Data &line, bool crossDetected, bool ordinary, uint32_t now);
  void stepCrossStop(uint32_t now);
  void runPausePointSequence(uint32_t elapsed, bool skipPitchUpAfterPoint4);
  void stepWaitClaw(uint32_t now);
  void stepScanFollow(const LineSensor4Data &line, uint32_t now);
  void stepPlaceTurn(uint32_t now);
  void stepSearch(const LineSensor4Data &line, bool ordinary, uint32_t now);

  // 运动与状态转换辅助
  void followLine(float position, uint32_t now, int basePwm);
  void driveBlindMidTurn(int direction);
  void driveSharpTurn(int direction);
  void driveThroughCross();
  void enterSearch(uint32_t now, bool fromBlindTurn = false);
  void startScanFollow(uint32_t now);
  void startFinalGrip(uint32_t now);
  void resetDebugControl(uint32_t now, uint8_t debugMode);

  // 超声波辅助监测
  void updateUltrasonicGuard(const UltrasonicData &us);
  void evaluateUltrasonicGripAssist(const UltrasonicData &us);

  MotorDrive &motors_;
  DualServoController &servos_;
  LineSensor4 &lineSensor_;
  UltrasonicSensor &ultrasonic_;
  int basePwm_;
  int sharpOuterPwm_;

  TrackingState state_;
  uint16_t pausePointCount_;
  bool debugControlEnabled_;
  uint32_t stateStartedAt_;
  uint32_t lastLineSeenAt_;

  SteeringState steering_;
  CrossLineState cross_;
  PauseActionState pause_;
  SearchState search_;
  GrabState grab_;
  UltrasonicState usState_;
};
