#pragma once

#include <Arduino.h>

constexpr uint8_t LINE_SENSOR4_COUNT = 4;
constexpr uint8_t LINE_SENSOR4_ALL_BLACK = 0x0F;

struct LineSensor4Config
{
  // 从左到右（车头视角）：外左(L2)、内左(L1)、内右(R1)、外右(R2)。
  uint8_t pins[LINE_SENSOR4_COUNT];
  bool analogInput;
  bool blackIsHigh;
  uint16_t blackThreshold; // Uno ADC 范围为 0~1023。
};

struct LineSensor4Data
{
  int raw[LINE_SENSOR4_COUNT];
  uint16_t normalized[LINE_SENSOR4_COUNT]; // 白底端点=0，黑线端点=1000。
  uint8_t digitalMask; // bit0=外左(L2)，bit1=内左(L1)，bit2=内右(R1)，bit3=外右(R2)；1 表示黑线。
  uint32_t signalSum;
  float position; // 非均匀强度加权位置：-2.0 外左，-0.5 内左，0 居中，+0.5 内右，+2.0 外右；丢线保留上次位置。
  bool lineDetected;
};

// 四路识别（中窄外宽探头分布）：判黑掩码及归一化强度加权位置。
class LineSensor4
{
public:
  explicit LineSensor4(const LineSensor4Config &config);
  void begin();
  LineSensor4Data read();
  void setLastPosition(float position);
  // 模拟模式：传入从左到右的四路白底/黑线 ADC 值。
  // 判黑仍使用 blackThreshold；标定端点影响归一化强度和加权位置。
  bool setCalibration(const int white[LINE_SENSOR4_COUNT],
                      const int black[LINE_SENSOR4_COUNT]);

private:
  LineSensor4Config config_;
  int whiteLevel_[LINE_SENSOR4_COUNT];
  int blackLevel_[LINE_SENSOR4_COUNT];
  float lastPosition_;
};
