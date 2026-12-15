#pragma once

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// 全局硬件引脚与控制参数配置（不含单车差异参数，单车参数见 car_configs.h）
// ============================================================================

// 电机 PWM 参数（基础循迹速度 basePwm 与急转弯转速 sharpOuterPwm 已按车号移至 car_configs.h）
constexpr int MOTOR_MIN_PWM = 40;
constexpr int MOTOR_MAX_PWM = 255;
constexpr int LEFT_PWM_TRIM = 0;
constexpr int RIGHT_PWM_TRIM = 0;
constexpr int STRAIGHT_TEST_PWM = 80;

constexpr int DRIVE_MAX_PWM = MOTOR_MAX_PWM -
    (LEFT_PWM_TRIM > RIGHT_PWM_TRIM ? LEFT_PWM_TRIM : RIGHT_PWM_TRIM);

static_assert(LEFT_PWM_TRIM >= 0 && RIGHT_PWM_TRIM >= 0 && DRIVE_MAX_PWM >= MOTOR_MIN_PWM,
              "PWM compensation must leave a valid common drive range");

// 舵机1水平引脚（舵机2引脚由 car_configs.h 按板型自动加载）
constexpr uint8_t PIN_SERVO1 = 4;
constexpr unsigned long SERVO_ROTATE_WAIT_MS = 500; // 舵机1水平转向到位等待 (ms)
constexpr unsigned long SERVO_PITCH_WAIT_MS  = 500; // 舵机2俯仰升降到位等待 (ms)

// 第4个暂停点后保持平放开关
constexpr bool KEEP_LEVEL_AFTER_POINT4 = true;

// 四路循迹 DO 数字引脚（车头视角从左到右：外左 L2、内左 L1、内右 R1、外右 R2；省去原中间 D6）
constexpr uint8_t PIN_LINE_L2 = 3;
constexpr uint8_t PIN_LINE_L1 = 5;
constexpr uint8_t PIN_LINE_R1 = 7;
constexpr uint8_t PIN_LINE_R2 = 2;

constexpr bool LINE_ANALOG_INPUT = false;
constexpr bool LINE_BLACK_IS_HIGH = false; // 实测低电平判黑（见黑=0，白底=1）
constexpr uint16_t LINE_BLACK_THRESHOLD = 0; // 数字模式不用阈值

// 超声波测距模块（HC-SR04）
constexpr uint8_t PIN_ULTRASONIC_TRIG = A0;
constexpr uint8_t PIN_ULTRASONIC_ECHO = A1;
constexpr unsigned long ULTRASONIC_SAMPLE_PERIOD_MS = 100;
constexpr unsigned long ULTRASONIC_TIMEOUT_US = 5000;
constexpr float ULTRASONIC_MIN_VALID_CM = 2.0f;
constexpr float ULTRASONIC_MAX_VALID_CM = 85.0f;
constexpr float ULTRASONIC_OBSTACLE_CM = 15.0f;
constexpr float ULTRASONIC_GRIP_MIN_CM = 3.0f;
constexpr float ULTRASONIC_GRIP_MAX_CM = 12.0f;

// 串口上报与主循环周期
constexpr unsigned long ADC_REPORT_PERIOD_MS = 100;
constexpr unsigned long CONTROL_PERIOD_MS = 10;

// 循迹转向控制参数（配合四路非均匀权重 {-2.0, -0.5, +0.5, +2.0}）
constexpr int STEERING_SIGN = +1; // 纯方向符号（+1 或 -1），比例增益由 POSITION_KP 控制
constexpr float CURVE_REDUCTION_PWM = 10.0f;
constexpr float POSITION_DEADBAND = 0.1f;
constexpr float POSITION_KP = 32.0f;
constexpr float POSITION_KD = 0.0f; // 四路数字量呈阶跃跳变，关闭 KD 避免反 S 弯换向时产生尖峰大摆动
constexpr float DERIVATIVE_FILTER = 0.25f;
constexpr float MAX_POSITION_RATE = 80.0f;
constexpr float MAX_STEERING_PWM = 80.0f;
constexpr float FOLLOW_INNER_STOP_PWM = 30.0f; // 弯道计算内轮 PWM 低于此值时直接停转(0)，避免被 MOTOR_MIN_PWM 拉高导致拐不过弯
constexpr float SHARP_ENTER_POSITION = 1.1f;   // 外侧单黑(±2.0)及同侧双黑(±1.25)均触发急转
constexpr float SHARP_EXIT_POSITION = 0.6f;    // 回到内侧单黑(±0.5)或居中(0.0)后退出急转
constexpr unsigned long SHARP_CONFIRM_MS = 10; // 仅做 1 帧消抖，快速响应弯道外侧探头
constexpr int SHARP_INNER_PWM = -65;           // D6 改接后全硬件 PWM：外侧急转采用近原地对称反转(-65/+80)，减小前进过冲

// 横线停车标记参数
constexpr uint8_t CROSS_LINE_MIN_BLACK_COUNT = 3;
constexpr uint8_t CROSS_HIT_WINDOW_FRAMES = 20;
constexpr uint8_t CROSS_HIT_REQUIRED_FRAMES = 2;
constexpr uint8_t CROSS_MERGE_WINDOW_FRAMES = 10; // 100ms 滑动窗口，用于斜切横线时合并左右探头先后压线
constexpr uint32_t CROSS_HIT_WINDOW_MASK = (1UL << CROSS_HIT_WINDOW_FRAMES) - 1UL;
constexpr unsigned long CROSS_LINE_CLEAR_MS = 60;
constexpr unsigned long CROSS_LINE_COOLDOWN_MS = 2500;
constexpr unsigned long CROSS_EXIT_IGNORE_OUTER_MS = 140; // 离开停车横线后短时屏蔽外侧 L2/R2，兼顾防蹭侧翼与第4点后及时入急弯
constexpr unsigned long BACKUP_CROSS_IGNORE_MS = 800; // 后退搜索恢复循迹后仅在此窗口内忽略旧横线，防止吞掉下一站
constexpr unsigned long CROSS_STOP_WAIT_MS = 1500;
constexpr uint8_t FINAL_PAUSE_POINT = 5;
constexpr int CROSS_PASS_PWM = 50;

// 第 5 个停车点之后的寻物与放块参数
constexpr unsigned long SCAN_FOLLOW_MS = 500;
constexpr unsigned long GRAB_RELEASE_MS = 800;
constexpr int PLACE_TURN_PWM = 200;
constexpr unsigned long PLACE_TURN_MS = 700;
constexpr unsigned long PLACE_FORWARD_MS = SCAN_FOLLOW_MS;

// 暂停点演示夹取时序
constexpr unsigned long PAUSE_GRIP_CLOSE_MS = 800;
constexpr unsigned long PAUSE_GRIP_HOLD_MS = 600;

// 丢线 / 摆头 / 后退搜索参数
constexpr unsigned long LOST_CONFIRM_MS = 300;        // 盲区延续超时（参考 app_track 300ms），避免单向过转导致背对赛道
constexpr unsigned long CENTER_LOST_CONFIRM_MS = 200; // 居中突发全白时的停车确认时长
constexpr int SEARCH_TURN_PWM = 85;                   // Search 发现外侧线后对称原地差速对准中心 PWM（D6/D9/D10/D11 全硬件 PWM）
constexpr int SEARCH_SWEEP_PWM = 85;                  // Search 对称原地差速摆头 PWM
constexpr unsigned long SEARCH_FIRST_SWEEP_MS = 150;  // 刚经历盲区单向转进 Search 时，首段同向只短补扫 150ms 即反扫另一侧
constexpr unsigned long SEARCH_SWEEP_MS = 800;        // 常规单向摆头周期（足够覆盖反 S 弯回扫）
constexpr unsigned long SEARCH_CONFIRM_MS = 50;
constexpr unsigned long SEARCH_SLOWDOWN_MS = 5000;
constexpr int SEARCH_SLOW_PWM = 60;
constexpr unsigned long SEARCH_SCAN_PHASE_MS = 1400;
constexpr int SEARCH_BACK_PWM = 100;
constexpr unsigned long SEARCH_BACK_MS = 150;
