#include "line_sensor4.h"

#include <math.h>

namespace
{
constexpr uint16_t NORMALIZED_MAX = 1000;
constexpr int ADC_MAX = 1023;
// 适配「中窄外宽」四路探头分布：外左(-2.0)、内左(-0.5)、内右(+0.5)、外右(+2.0)。
const float POSITION_WEIGHTS[LINE_SENSOR4_COUNT] = {-2.0f, -0.5f, 0.5f, 2.0f};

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

LineSensor4::LineSensor4(const LineSensor4Config &config)
    : config_(config), lastPosition_(0.0f)
{
  for (uint8_t i = 0; i < LINE_SENSOR4_COUNT; ++i)
  {
    whiteLevel_[i] = config_.blackThreshold;
    blackLevel_[i] = config_.blackIsHigh ? ADC_MAX : 0;
  }
}

void LineSensor4::begin()
{
  lastPosition_ = 0.0f;
  for (uint8_t i = 0; i < LINE_SENSOR4_COUNT; ++i)
    pinMode(config_.pins[i], INPUT);
}

void LineSensor4::setLastPosition(float position)
{
  lastPosition_ = position;
}

LineSensor4Data LineSensor4::read()
{
  LineSensor4Data data = {};
  float weightedSum = 0.0f;

  for (uint8_t i = 0; i < LINE_SENSOR4_COUNT; ++i)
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

bool LineSensor4::setCalibration(const int white[LINE_SENSOR4_COUNT],
                                 const int black[LINE_SENSOR4_COUNT])
{
  if (white == nullptr || black == nullptr)
    return false;
  // 先验证全部通道，避免失败时只更新部分标定。
  for (uint8_t i = 0; i < LINE_SENSOR4_COUNT; ++i)
  {
    if (white[i] < 0 || white[i] > ADC_MAX || black[i] < 0 || black[i] > ADC_MAX ||
        white[i] == black[i])
      return false;
  }
  for (uint8_t i = 0; i < LINE_SENSOR4_COUNT; ++i)
  {
    whiteLevel_[i] = white[i];
    blackLevel_[i] = black[i];
  }
  return true;
}
