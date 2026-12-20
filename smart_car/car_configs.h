#pragma once
#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// 车辆差异参数配置表（A~E 共 5 组，每组 30 辆，共 150 辆：a1~e30）
//
// 修改某辆车参数时，只需找到对应行并替换括号里的 10 个数值：
//   CAR_DEF(舵机1中, 舵机1右, 舵机1左,  舵机2抬起仰角, 舵机2降下水平角,  夹爪闭合, 夹爪张开,  板型,  基础速度, 急转弯转速)
//
// 板型编号（单片机接口一键配置，仅支持 1 或 2，填错会编译报错）：
//   1 = 1号板：电机 (6, 9, 10, 11)，舵机2 = A4
//   2 = 2号板：电机 (11, 10, 9, 6)，舵机2 = 13
//
// 提示：使用模式 4（夹爪标定）或模式 6（双舵机标定）后，在串口发送 p，
//       会直接打印本车完整的 #define CAR_CFG_xxx 整行代码，复制到下方替换即可。
// ============================================================================

// 未单独标定的车辆共用默认参数
#define CAR_CFG_DEFAULT CAR_DEF( 140, 60, 180,   130, 150,   100.0f, 140.0f,   1,   65, 80 )

// ======================== A 组 (a1 ~ a30) ========================
#define CAR_CFG_A1   CAR_CFG_DEFAULT
#define CAR_CFG_A2   CAR_CFG_DEFAULT
#define CAR_CFG_A3   CAR_DEF(80, 40, 120,   150, 100,   180.0f, 20.0f,   1,   65, 80 )
#define CAR_CFG_A4   CAR_CFG_DEFAULT
#define CAR_CFG_A5   CAR_CFG_DEFAULT
#define CAR_CFG_A6   CAR_DEF( 80, 40, 110,   150, 100,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A7   CAR_DEF( 100, 50, 140,   150, 80,   30.0f, 90.0f,   1,   65, 80 )
#define CAR_CFG_A8   CAR_CFG_DEFAULT
#define CAR_CFG_A9   CAR_CFG_DEFAULT
#define CAR_CFG_A10  CAR_CFG_DEFAULT
#define CAR_CFG_A11  CAR_CFG_DEFAULT
#define CAR_CFG_A12  CAR_DEF( 80, 50, 120,   150, 70,   170.0f, 100.0f,   2,   90, 110 )
#define CAR_CFG_A13  CAR_DEF( 80, 60, 110,   130, 80,   0.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_A14  CAR_DEF( 100, 70, 130,   130, 70,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A15  CAR_CFG_DEFAULT
#define CAR_CFG_A16  CAR_CFG_DEFAULT
#define CAR_CFG_A17  CAR_CFG_DEFAULT
#define CAR_CFG_A18  CAR_CFG_DEFAULT
#define CAR_CFG_A19  CAR_CFG_DEFAULT
#define CAR_CFG_A20  CAR_DEF( 100, 70, 130,   160, 120,   0.0f, 80.0f,   1,   65, 80 )
#define CAR_CFG_A21  CAR_DEF( 80, 40, 120,   70, 0,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A22   CAR_DEF( 100, 60, 120,   150, 100,   180.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A23  CAR_DEF( 110, 80, 150,   50, 0,   180.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_A24  CAR_DEF( 85, 120, 50,   120, 70,   0.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_A25  CAR_DEF( 90, 50, 130,   150, 80,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A26  CAR_DEF( 30, 0, 60,   140, 90,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A27  CAR_DEF( 100, 60, 120,   140, 100,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_A28  CAR_DEF( 90, 60, 120,   60, 90,   0.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_A29  CAR_DEF( 100, 60, 120,   120, 90,   100.0f, 130.0f,   1,   65, 80 )
#define CAR_CFG_A30  CAR_CFG_DEFAULT

// ======================== B 组 (b1 ~ b30) ========================
#define CAR_CFG_B1   CAR_CFG_DEFAULT
#define CAR_CFG_B2   CAR_DEF( 100, 60, 140,   150, 100,   60.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_B3   CAR_DEF( 80, 40, 110,   150, 100,   80.0f, 90.0f,   2,   65, 80 )
#define CAR_CFG_B4   CAR_CFG_DEFAULT
#define CAR_CFG_B5   CAR_DEF( 80, 50, 120,   150, 100,   80.0f, 140.0f,   1,   65, 80 )
#define CAR_CFG_B6   CAR_DEF( 100, 70, 130,   130, 80,   50.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_B7   CAR_CFG_DEFAULT
#define CAR_CFG_B8   CAR_DEF( 90, 60, 130,   140, 100,   50.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_B9   CAR_DEF( 130, 80, 160,   150, 90,   50.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_B10  CAR_DEF( 90, 50, 130,   150, 90,   60.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_B11  CAR_DEF( 100, 130, 60,   0, 40,   0.0f, 50.0f,   2,   65, 80 )
#define CAR_CFG_B12  CAR_DEF( 80, 40, 110,   150, 100,   150.0f, 180.0f,   1,   55, 70 )
#define CAR_CFG_B13  CAR_DEF( 80, 50, 120,   150, 90,   70.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_B14  CAR_DEF( 90, 50, 120,   160, 90,   60.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_B15  CAR_DEF( 90, 50, 120,   100, 40,   60.0f, 130.0f,   1,   65, 80 )
#define CAR_CFG_B16  CAR_DEF( 90, 60, 120,   60, 5,   60.0f, 100.0f,   2, 65, 80 )
#define CAR_CFG_B17  CAR_DEF( 140, 100, 170,   150, 80,   60.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_B18  CAR_DEF( 140, 60, 180,   130, 150,   70.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_B19  CAR_DEF( 90, 50, 120,   150, 80,   120.0f, 160.0f,   1,   65, 80 )
#define CAR_CFG_B20  CAR_DEF( 100, 60, 140,   150, 100,   80.0f, 120.0f,   1,   60, 80 )
#define CAR_CFG_B21  CAR_DEF( 80, 40, 120,   30, 50,   40.0f, 60.0f,   1,   65, 80 )
#define CAR_CFG_B22  CAR_DEF( 100, 50, 110,   160, 90,   120.0f, 150.0f,   1,   65, 80 )
#define CAR_CFG_B23  CAR_CFG_DEFAULT
#define CAR_CFG_B24  CAR_CFG_DEFAULT
#define CAR_CFG_B25  CAR_CFG_DEFAULT
#define CAR_CFG_B26  CAR_CFG_DEFAULT
#define CAR_CFG_B27  CAR_CFG_DEFAULT
#define CAR_CFG_B28  CAR_DEF( 30, 0, 70,   20, 50,   20.0f, 170.0f,   1,   65, 70 )
#define CAR_CFG_B29  CAR_DEF( 100, 70, 130,   60, 80,   70.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_B30  CAR_DEF( 100, 70, 130,   60, 80,   70.0f, 100.0f,   1,   65, 80 )

// ======================== C 组 (c1 ~ c30) ========================
#define CAR_CFG_C1   CAR_CFG_DEFAULT
#define CAR_CFG_C2   CAR_CFG_DEFAULT
#define CAR_CFG_C3   CAR_DEF( 90, 50, 120,   140, 80,   0.0f, 110.0f,   2,   65, 80 )
#define CAR_CFG_C4   CAR_DEF( 120, 80, 150,   160, 100,   20.0f, 110.0f,   2,   65, 80 )
#define CAR_CFG_C5   CAR_DEF( 80, 50, 120,   150, 90,   0.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_C6   CAR_CFG_DEFAULT
#define CAR_CFG_C7   CAR_CFG_DEFAULT
#define CAR_CFG_C8   CAR_CFG_DEFAULT
#define CAR_CFG_C9   CAR_DEF( 95, 50, 130,   130, 70,   0.0f, 90.0f,   1,   65, 80 )
#define CAR_CFG_C10  CAR_CFG_DEFAULT
#define CAR_CFG_C11  CAR_DEF( 95, 50, 130,   130, 70,   0.0f, 90.0f,   1,   65, 80 )
#define CAR_CFG_C12  CAR_CFG_DEFAULT
#define CAR_CFG_C13  CAR_CFG_DEFAULT
#define CAR_CFG_C14  CAR_DEF( 100, 60, 120,   140, 100,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_C15  CAR_DEF( 80, 40, 120,   120, 60,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_C16  CAR_CFG_DEFAULT
#define CAR_CFG_C17  CAR_DEF( 80, 50, 110,   140, 90,   0.0f, 90.0f,   1,   65, 80 )
#define CAR_CFG_C18  CAR_DEF( 90, 50, 120,   140, 90,   0.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_C19  CAR_CFG_DEFAULT
#define CAR_CFG_C20  CAR_DEF( 70, 30, 100,   50, 80,   30.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_C21  CAR_CFG_DEFAULT
#define CAR_CFG_C22  CAR_DEF( 90, 50, 130,   150, 100,   0.0f, 110.0f,   1,   65, 80 )
#define CAR_CFG_C23  CAR_DEF( 50, 20, 80,   150, 100,   0.0f, 130.0f,   1,   65, 80 )
#define CAR_CFG_C24  CAR_DEF( 100, 70, 130,   150, 100,   0.0f, 100.0f,   1,   75, 90 )
#define CAR_CFG_C25  CAR_CFG_DEFAULT
#define CAR_CFG_C26  CAR_DEF( 110, 70, 130,   150, 80,   60.0f, 150.0f,   1,   75, 90 )
#define CAR_CFG_C27  CAR_DEF( 100, 70, 130,   150, 80,   70.0f, 100.0f,   1,   75, 90 )
#define CAR_CFG_C28  CAR_DEF( 140, 100, 170,   160, 100,   60.0f, 150.0f,   1,   65, 80 )
#define CAR_CFG_C29  CAR_DEF( 70, 100, 30,   20, 90,   10.0f, 140.0f,   2,   75, 80 )
#define CAR_CFG_C30  CAR_DEF( 140, 60, 180,   130, 150,   0.0f, 120.0f,   2,   65, 80 )

// ======================== D 组 (d1 ~ d30) ========================
#define CAR_CFG_D1   CAR_DEF( 80, 50, 120,   90, 120,   80.0f, 110.0f,   2,   65, 90 )
#define CAR_CFG_D2   CAR_CFG_DEFAULT
#define CAR_CFG_D3   CAR_DEF( 80, 50, 120,   50, 90,   80.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_D4   CAR_DEF( 150, 120, 180,   30, 50,   80.0f, 110.0f,   1,   65, 80 )
#define CAR_CFG_D5   CAR_DEF( 60, 40, 80,   60, 90,   80.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_D6   CAR_CFG_DEFAULT
#define CAR_CFG_D7   CAR_CFG_DEFAULT
#define CAR_CFG_D8   CAR_DEF( 80, 50, 120,   110, 130,   90.0f, 120.0f,   2,   55, 70 )
#define CAR_CFG_D9   CAR_DEF( 65, 20, 100,   70, 95,   80.0f, 110.0f,   1,   65, 80 )
#define CAR_CFG_D10  CAR_DEF( 95, 50, 120,   60, 85,   100.0f, 180.0f,   2,   65, 80 )
#define CAR_CFG_D11  CAR_DEF( 100, 65, 130,   10, 35,   0.0f, 30.0f,   2,   55, 70 )
#define CAR_CFG_D12  CAR_DEF( 90, 65, 130,   50, 80,   0.0f, 120.0f,   2,   65, 80 )
#define CAR_CFG_D13  CAR_DEF( 80, 50, 120,   70, 90,   80.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_D14  CAR_DEF( 95, 60, 125,   70, 90,   80.0f, 120.0f,   2,   65, 80 )
#define CAR_CFG_D15  CAR_CFG_DEFAULT
#define CAR_CFG_D16  CAR_DEF( 100, 70, 130,   80, 110,   80.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_D17  CAR_CFG_DEFAULT
#define CAR_CFG_D18  CAR_DEF( 50, 20, 90,   50, 75,   80.0f, 120.0f,   2,   75, 95 )
#define CAR_CFG_D19  CAR_DEF( 80, 40, 100,   40, 80,   75.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_D20  CAR_DEF( 150, 120, 180,   40, 70,   80.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_D21  CAR_DEF( 80, 40, 120,   30, 50,   40.0f, 60.0f,   1,   65, 80 )
#define CAR_CFG_D22  CAR_CFG_DEFAULT
#define CAR_CFG_D23  CAR_CFG_DEFAULT
#define CAR_CFG_D24  CAR_DEF( 90, 50, 120,   130, 85,   90.0f, 140.0f,   1,   75, 80 )
#define CAR_CFG_D25  CAR_DEF( 80, 40, 120,   160, 80,   80.0f, 120.0f,   1,   65, 80 )
#define CAR_CFG_D26  CAR_DEF( 90, 60, 120,   60, 85,   60.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_D27  CAR_DEF( 130, 100, 160,   50, 80,   80.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_D28  CAR_DEF( 150, 120, 180,   70, 100,   10.0f, 50.0f,   1,   65, 80 )
#define CAR_CFG_D29  CAR_DEF( 150, 120, 180,   70, 100,   10.0f, 50.0f,   1,   65, 80 )
#define CAR_CFG_D30  CAR_DEF( 80, 40, 140,   100, 170,   0.0f, 60.0f,   1,   75, 90 )

// ======================== E 组 (e1 ~ e30) ========================
#define CAR_CFG_E1   CAR_DEF( 90, 60, 140,   160, 80,   75.0f, 100.0f,   2,   65, 70 )
#define CAR_CFG_E2   CAR_DEF( 90, 60, 150,   150, 95,   80.0f, 115.0f,   1,   65, 80 )
#define CAR_CFG_E3   CAR_CFG_DEFAULT
#define CAR_CFG_E4   CAR_DEF( 80, 45, 120,   150, 80,   80.0f, 110.0f,   1,   65, 80 )
#define CAR_CFG_E5   CAR_DEF( 80, 50, 120,   160, 100,   70.0f, 110.0f,   1,   70, 80 )
#define CAR_CFG_E6   CAR_CFG_DEFAULT
#define CAR_CFG_E7   CAR_DEF( 80, 40, 120,   150, 80,   80.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_E8   CAR_DEF( 100, 60, 130,   80, 130,   130.0f, 155.0f,   1,   65, 80 )
#define CAR_CFG_E9   CAR_CFG_DEFAULT
#define CAR_CFG_E10  CAR_DEF( 80, 50, 110,   150, 100,   90.0f, 110.0f,   2,   65, 80 )
#define CAR_CFG_E11  CAR_DEF( 100, 70, 140,   150, 80,   80.0f, 100.0f,   1,   75, 90 )
#define CAR_CFG_E12  CAR_DEF( 100, 40, 130,   150, 100,   0.0f, 20.0f,   1,   65, 80 )
#define CAR_CFG_E13  CAR_DEF( 80, 40, 120,   120, 60,   80.0f, 100.0f,   2,   70, 85 )
#define CAR_CFG_E14  CAR_CFG_DEFAULT
#define CAR_CFG_E15  CAR_CFG_DEFAULT
#define CAR_CFG_E16  CAR_DEF( 90, 120, 60,   50, 10,   80.0f, 100.0f,   2,   75, 90 )
#define CAR_CFG_E17  CAR_DEF( 85, 50, 130,   150, 90,   60.0f, 100.0f,   2,   55, 70 )
#define CAR_CFG_E18  CAR_DEF( 85, 120, 50,   30, 65,   80.0f, 110.0f,   1, 65, 80 )
#define CAR_CFG_E19  CAR_DEF(120, 70, 130,   150, 100,   150.0f, 180.0f,   2,   55, 80 )
#define CAR_CFG_E20  CAR_DEF( 100, 50, 140,   140, 80,   70.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_E21  CAR_DEF( 85, 50, 120,   130, 90,   60.0f, 100.0f,   2, 65, 105 )
#define CAR_CFG_E22  CAR_DEF( 80, 50, 120,   30, 60,   80.0f, 100.0f,   2,   70, 90 )
#define CAR_CFG_E23  CAR_DEF( 30, 0, 60,   155, 90,   80.0f, 100.0f,   2,   65, 80 )
#define CAR_CFG_E24  CAR_DEF( 60, 30, 90,   130, 90,   0.0f, 100.0f,   2,   90, 100)
#define CAR_CFG_E25  CAR_DEF( 90, 60, 120,   130, 90,   0.0f, 100.0f,   1,   65, 80 )
#define CAR_CFG_E26  CAR_DEF( 110, 70, 140,   150, 90,   80.0f, 110.0f,   1,   65, 80 )
#define CAR_CFG_E27  CAR_DEF( 80, 40, 120,   160, 120,   0.0f, 100.0f,   2,   65, 95 )
#define CAR_CFG_E28  CAR_DEF( 85, 60, 120,   150, 85,   60.0f, 100.0f,   1,   55, 80 )
#define CAR_CFG_E29  CAR_DEF( 80, 40, 120,   130, 90,   0.0f, 100.0f,   2,   65, 95 )
#define CAR_CFG_E30  CAR_DEF( 100, 70, 150,   140, 90,   75.0f, 110.0f,   1,   65, 80 )


// CAR_ID 解析、大小写/前导零兼容与编译期校验（内部实现）
#include "car_id_resolver.h"
