#pragma once

#include <Arduino.h>

constexpr uint8_t LINE_SENSOR5_COUNT = 5;
constexpr uint8_t LINE_SENSOR5_ALL_BLACK = 0x1F;

struct LineSensor5Config
{
  // 从左到右：最左、左中、中间、右中、最右。
  uint8_t pins[LINE_SENSOR5_COUNT];
  bool analogInput;
  bool blackIsHigh;
  uint16_t blackThreshold; // Uno ADC 范围为 0~1023。
};

struct LineSensor5Data
{
  int raw[LINE_SENSOR5_COUNT];
  uint16_t normalized[LINE_SENSOR5_COUNT]; // 白底端点=0，黑线端点=1000。
  uint8_t digitalMask; // bit0 为最左，bit4 为最右；1 表示黑线。
  uint32_t signalSum;
  float position; // 强度加权位置：-2 最左，0 居中，+2 最右；丢线保留上次位置。
  bool lineDetected;
};

// 五路识别：判黑掩码及归一化强度加权位置，参考 ../smart_car 的 LineSensor。
class LineSensor5
{
public:
  explicit LineSensor5(const LineSensor5Config &config);
  void begin();
  LineSensor5Data read();
  // 模拟模式：传入从左到右的五路白底/黑线 ADC 值。
  // 判黑仍使用 blackThreshold；标定端点影响归一化强度和加权位置。
  bool setCalibration(const int white[LINE_SENSOR5_COUNT],
                      const int black[LINE_SENSOR5_COUNT]);

private:
  LineSensor5Config config_;
  int whiteLevel_[LINE_SENSOR5_COUNT];
  int blackLevel_[LINE_SENSOR5_COUNT];
  float lastPosition_;
};
