#pragma once

#include <Arduino.h>

struct UltrasonicConfig
{
  uint8_t trigPin;
  uint8_t echoPin;
  unsigned long samplePeriodMs; // 采样周期（ms）
  unsigned long timeoutUs;      // 回波超时（us），兼顾量程与主循环实时性
  float minValidCm;             // 最小有效距离（cm）
  float maxValidCm;             // 最大有效距离（cm）
};

struct UltrasonicData
{
  float rawCm;             // 单次原始测距（cm），无效时为 -1
  float filteredCm;        // 中值滤波后距离（cm），无效时为 -1
  bool valid;              // 当前距离读数是否有效
  uint32_t lastSampleAt;   // 最近一次采样时间戳（ms）
  uint16_t sampleCount;    // 累计采样次数
};

// HC-SR04 超声波测距模块（支持周期采样与 3 点中值滤波）
class UltrasonicSensor
{
public:
  explicit UltrasonicSensor(const UltrasonicConfig &config);

  void begin();
  void reset();

  // 按配置周期触发一次测距；本帧执行了采样时返回 true
  bool update(uint32_t now);

  const UltrasonicData &data() const;
  float distanceCm() const;
  bool isObstacleWithin(float thresholdCm) const;
  bool isTargetWithin(float minCm, float maxCm) const;

private:
  static constexpr uint8_t FILTER_WINDOW = 3;

  float readRawCm() const;
  static float median3(float a, float b, float c);

  UltrasonicConfig config_;
  UltrasonicData data_;
  float window_[FILTER_WINDOW];
  uint8_t windowIndex_;
  uint8_t windowCount_;
  bool hasSampled_;
};
