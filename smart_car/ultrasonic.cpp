#include "ultrasonic.h"

UltrasonicSensor::UltrasonicSensor(const UltrasonicConfig &config)
    : config_(config),
      data_{-1.0f, -1.0f, false, 0, 0},
      window_{0.0f, 0.0f, 0.0f},
      windowIndex_(0),
      windowCount_(0),
      hasSampled_(false)
{
}

void UltrasonicSensor::begin()
{
  pinMode(config_.trigPin, OUTPUT);
  digitalWrite(config_.trigPin, LOW);
  pinMode(config_.echoPin, INPUT);
  reset();
}

void UltrasonicSensor::reset()
{
  data_.rawCm = -1.0f;
  data_.filteredCm = -1.0f;
  data_.valid = false;
  data_.lastSampleAt = 0;
  data_.sampleCount = 0;
  for (uint8_t i = 0; i < FILTER_WINDOW; ++i)
    window_[i] = 0.0f;
  windowIndex_ = 0;
  windowCount_ = 0;
  hasSampled_ = false;
}

float UltrasonicSensor::readRawCm() const
{
  digitalWrite(config_.trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(config_.trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(config_.trigPin, LOW);

  const unsigned long durationUs = pulseIn(config_.echoPin, HIGH, config_.timeoutUs);
  if (durationUs == 0)
    return -1.0f;

  // 声速按 343 m/s 计算：距离(cm) = 往返时间(us) * 0.0343 / 2
  const float cm = static_cast<float>(durationUs) * 0.01715f;
  if (cm < config_.minValidCm || cm > config_.maxValidCm)
    return -1.0f;

  return cm;
}

float UltrasonicSensor::median3(float a, float b, float c)
{
  if (a > b)
  {
    const float t = a;
    a = b;
    b = t;
  }
  if (b > c)
  {
    const float t = b;
    b = c;
    c = t;
  }
  if (a > b)
  {
    const float t = a;
    a = b;
    b = t;
  }
  return b;
}

bool UltrasonicSensor::update(uint32_t now)
{
  if (hasSampled_ && (now - data_.lastSampleAt < config_.samplePeriodMs))
    return false;

  hasSampled_ = true;
  data_.lastSampleAt = now;
  ++data_.sampleCount;

  const float raw = readRawCm();
  data_.rawCm = raw;

  if (raw < 0.0f)
  {
    data_.valid = false;
    data_.filteredCm = -1.0f;
    return true;
  }

  window_[windowIndex_] = raw;
  windowIndex_ = static_cast<uint8_t>((windowIndex_ + 1) % FILTER_WINDOW);
  if (windowCount_ < FILTER_WINDOW)
    ++windowCount_;

  if (windowCount_ < FILTER_WINDOW)
  {
    float sum = 0.0f;
    for (uint8_t i = 0; i < windowCount_; ++i)
      sum += window_[i];
    data_.filteredCm = sum / static_cast<float>(windowCount_);
  }
  else
  {
    data_.filteredCm = median3(window_[0], window_[1], window_[2]);
  }

  data_.valid = true;
  return true;
}

const UltrasonicData &UltrasonicSensor::data() const
{
  return data_;
}

float UltrasonicSensor::distanceCm() const
{
  return data_.valid ? data_.filteredCm : -1.0f;
}

bool UltrasonicSensor::isObstacleWithin(float thresholdCm) const
{
  return data_.valid && data_.filteredCm <= thresholdCm;
}

bool UltrasonicSensor::isTargetWithin(float minCm, float maxCm) const
{
  return data_.valid && data_.filteredCm >= minCm && data_.filteredCm <= maxCm;
}
