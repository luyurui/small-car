#include "line_sensor5.h"

#include <math.h>

namespace
{
constexpr uint16_t NORMALIZED_MAX = 1000;
constexpr int ADC_MAX = 1023;
const int8_t POSITION_WEIGHTS[LINE_SENSOR5_COUNT] = {-2, -1, 0, 1, 2};

uint16_t normalizeSample(int raw, int white, int black)
{
  if (white == black)
    return 0;

  float value = static_cast<float>(raw - white) * NORMALIZED_MAX / (black - white);
  if (value < 0.0f)
    value = 0.0f;
  else if (value > NORMALIZED_MAX)
    value = NORMALIZED_MAX;
  return static_cast<uint16_t>(lroundf(value));
}
}

LineSensor5::LineSensor5(const LineSensor5Config &config)
    : config_(config), lastPosition_(0.0f)
{
  for (uint8_t i = 0; i < LINE_SENSOR5_COUNT; ++i)
  {
    whiteLevel_[i] = config_.blackThreshold;
    blackLevel_[i] = config_.blackIsHigh ? ADC_MAX : 0;
  }
}

void LineSensor5::begin()
{
  lastPosition_ = 0.0f;
  for (uint8_t i = 0; i < LINE_SENSOR5_COUNT; ++i)
    pinMode(config_.pins[i], INPUT);
}

LineSensor5Data LineSensor5::read()
{
  LineSensor5Data data = {};
  float weightedSum = 0.0f;

  for (uint8_t i = 0; i < LINE_SENSOR5_COUNT; ++i)
  {
    bool black;
    if (config_.analogInput)
    {
      data.raw[i] = analogRead(config_.pins[i]);
      data.normalized[i] = normalizeSample(data.raw[i], whiteLevel_[i], blackLevel_[i]);
      const int threshold = static_cast<int>(config_.blackThreshold);
      black = config_.blackIsHigh ? data.raw[i] > threshold : data.raw[i] < threshold;
    }
    else
    {
      data.raw[i] = digitalRead(config_.pins[i]);
      black = data.raw[i] == (config_.blackIsHigh ? HIGH : LOW);
      data.normalized[i] = black ? NORMALIZED_MAX : 0;
    }

    if (black)
      data.digitalMask |= static_cast<uint8_t>(1U << i);
    data.signalSum += data.normalized[i];
    weightedSum += POSITION_WEIGHTS[i] * static_cast<float>(data.normalized[i]);
  }

  data.lineDetected = data.digitalMask != 0;
  if (data.lineDetected && data.signalSum != 0)
    lastPosition_ = weightedSum / data.signalSum;
  data.position = lastPosition_;
  return data;
}

bool LineSensor5::setCalibration(const int white[LINE_SENSOR5_COUNT],
                                 const int black[LINE_SENSOR5_COUNT])
{
  if (white == nullptr || black == nullptr)
    return false;
  // 先验证全部通道，避免失败时只更新部分标定。
  for (uint8_t i = 0; i < LINE_SENSOR5_COUNT; ++i)
  {
    if (white[i] < 0 || white[i] > ADC_MAX || black[i] < 0 || black[i] > ADC_MAX ||
        white[i] == black[i])
      return false;
  }
  for (uint8_t i = 0; i < LINE_SENSOR5_COUNT; ++i)
  {
    whiteLevel_[i] = white[i];
    blackLevel_[i] = black[i];
  }
  return true;
}
