#ifndef CHASSIS_H
#define CHASSIS_H

#include "robot_def.h"
#include "general_def.h"

/* 根据 robot_def.h 中的机械参数自动计算的通用底盘几何常量 */
#define HALF_WHEEL_BASE  (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)    // 半轮距
#define PERIMETER_WHEEL  (RADIUS_WHEEL * 2 * PI) // 轮子周长 (mm)
#define SQRT2_DIV_2      0.70710678f             // cos(45°) = sin(45°) = √2 / 2

/* 物理单位与底盘内部控制量(M3508转子RPM)换算系数 */
// 线速度 m/s -> 轮缘线速度对应的电机转子 RPM: 60 * 减速比 / 轮周长(m)
#define MPS_TO_MOTOR_RPM    (60.0f * REDUCTION_RATIO_WHEEL / (PERIMETER_WHEEL * 1e-3f))
// 角速度 rad/s -> omni.h 内部 wz 标度 (使得 wz * (R_mm * DEGREE_2_RAD) = omega * R_m * MPS_TO_MOTOR_RPM)
#define RADPS_TO_CHASSIS_WZ (MPS_TO_MOTOR_RPM / (1000.0f * DEGREE_2_RAD))

/**
 * @brief 四轮底盘正运动学解算输出速度结构体
 */
typedef struct
{
    float lf; // 左前轮 (十字全向轮时为前轮)
    float rf; // 右前轮 (十字全向轮时为右轮)
    float lb; // 左后轮 (十字全向轮时为左轮)
    float rb; // 右后轮 (十字全向轮时为后轮)
} Chassis_Wheel_Speed_s;

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 *
 */
void ChassisInit();

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H
