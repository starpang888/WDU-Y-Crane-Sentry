#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 32u // 兼容视觉自瞄(18B)与ROS2底盘控制(22B)
#define VISION_SEND_SIZE 48u // 4B帧头 + 2B cmd_id + 2B flag + 6*4B float + 2B CRC16 = 34字节

/* Seasky 协议 cmd_id 约定 */
#define VISION_CMD_ID_AIM     0x0001u // 上位机 -> MCU: 视觉自瞄 (2 floats: pitch, yaw)
#define VISION_CMD_ID_SEND    0x0002u // MCU -> 上位机: 姿态+底盘速度 (6 floats: yaw, pitch, roll, vx, vy, wz)
#define VISION_CMD_ID_CHASSIS        0x0003u // 上位机 -> MCU: ROS2底盘速度 (3 floats: vx[m/s], vy[m/s], wz[rad/s])
#define VISION_CMD_ID_GIMBAL_REL_YAW 0x0004u // MCU -> 上位机: 云台相对底盘 yaw (1 float: rad, 逆时针为正)

/* Seasky 16位 flags_register 位域约定:
 * 发送(MCU -> 上位机): bits[1:0] = enemy_color, bits[3:2] = work_mode, bit[4] = ros_ctrl_active, bits[15:8] = bullet_speed
 * 接收(上位机 -> MCU):
 *   cmd_id=0x0001: bits[1:0] = fire_mode, bits[3:2] = target_state, bits[15:8] = target_type
 *   cmd_id=0x0003: bits[1:0] = ros_chassis_mode (0=正常导航, 1=导航小陀螺, 2=导航底盘跟随云台)
 */

#pragma pack(1)
typedef enum
{
	NO_FIRE = 0,
	AUTO_FIRE = 1,
	AUTO_AIM = 2
} Fire_Mode_e;

typedef enum
{
	NO_TARGET = 0,
	TARGET_CONVERGING = 1,
	READY_TO_FIRE = 2
} Target_State_e;

typedef enum
{
	NO_TARGET_NUM = 0,
	HERO1 = 1,
	ENGINEER2 = 2,
	INFANTRY3 = 3,
	INFANTRY4 = 4,
	INFANTRY5 = 5,
	OUTPOST = 6,
	SENTRY = 7,
	BASE = 8
} Target_Type_e;

typedef enum
{
	ROS_CHASSIS_NORMAL = 0, // 正常导航 (使用上位机下发 vx, vy, wz)
	ROS_CHASSIS_SPIN   = 1, // 导航小陀螺 (使用上位机 vx, vy, 下位机自控小陀螺与动态降速)
	ROS_CHASSIS_FOLLOW = 2, // 导航底盘跟随云台 (使用上位机 vx, vy, 下位机自动对齐车头)
} Ros_Chassis_Mode_e;

typedef struct
{
	Fire_Mode_e fire_mode;
	Target_State_e target_state;
	Target_Type_e target_type;

	float pitch;
	float yaw;
	uint8_t aim_updated; // 1=收到新的 0x0001 帧待消费, 0=已消费或无新帧

	/* ROS2 下发底盘速度指令 (云台/雷达坐标系 REP-103: vx前+, vy左+, wz逆时针+) */
	float chassis_vx; // m/s
	float chassis_vy; // m/s
	float chassis_wz; // rad/s
	Ros_Chassis_Mode_e ros_chassis_mode; // 0x0003 flags_register bits[1:0]
} Vision_Recv_s;

typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
	VISION_MODE_AIM = 0,
	VISION_MODE_SMALL_BUFF = 1,
	VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Bullet_Speed_e;

typedef struct
{
	Enemy_Color_e enemy_color;
	Work_Mode_e work_mode;
	Bullet_Speed_e bullet_speed;
	uint8_t ros_ctrl_active; // 1=当前允许ROS2控制底盘, 0=手动/急停

	float yaw;
	float pitch;
	float roll;

	/* 底盘编码器逆运动学解算的真实速度 (REP-103: vx前+, vy左+, wz逆时针+) */
	float real_vx; // m/s
	float real_vy; // m/s
	float real_wz; // rad/s

	/* 云台相对底盘 yaw（REP-103，逆时针为正） */
	float gimbal_rel_yaw;         // rad
	uint8_t gimbal_rel_yaw_valid; // 1=角度有效, 0=无效
} Vision_Send_s;
#pragma pack()

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);

/**
 * @brief 发送视觉数据
 *
 */
void VisionSend();

/**
 * @brief 设置视觉发送标志位
 *
 * @param enemy_color
 * @param work_mode
 * @param bullet_speed
 */
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 * @param roll
 */
void VisionSetAltitude(float yaw, float pitch, float roll);

/**
 * @brief 设置上报给上位机的底盘实际速度 (ROS2 REP-103 坐标系)
 *
 * @param vx 前进线速度 (m/s, 向前为正)
 * @param vy 横移线速度 (m/s, 向左为正)
 * @param wz 旋转角速度 (rad/s, 逆时针为正)
 */
void VisionSetChassisVel(float vx, float vy, float wz);

/**
 * @brief 设置上报给上位机的云台相对底盘 yaw 角 (REP-103, 逆时针为正)
 *
 * @param yaw_rad 相对角 (rad, [-pi, pi])
 * @param valid   1=有效, 0=无效(发送 0.0f 且 flags bit0=0)
 */
void VisionSetGimbalRelativeYaw(float yaw_rad, uint8_t valid);

/**
 * @brief 设置上报给上位机的 ROS2 接管状态位
 *
 * @param active 1=ROS2接管使能中, 0=手动或急停
 */
void VisionSetRosActive(uint8_t active);

/**
 * @brief 检查视觉上位机是否在线
 *
 * @return uint8_t 1=在线, 0=离线或未初始化
 */
uint8_t VisionIsOnline(void);

/**
 * @brief 原子消费一帧最新的 0x0001 云台目标数据(防 ISR/任务竞态与重复叠加)
 *
 * @param yaw_delta    输出相对 Yaw 增量(度), 不需要可传 NULL
 * @param pitch_delta  输出相对 Pitch 增量(度), 不需要可传 NULL
 * @param target_state 输出目标状态标志位, 不需要可传 NULL
 * @return uint8_t 1=成功消费到新帧, 0=无新帧
 */
uint8_t VisionConsumeAim(float *yaw_delta, float *pitch_delta, Target_State_e *target_state);

#endif // !MASTER_PROCESS_H