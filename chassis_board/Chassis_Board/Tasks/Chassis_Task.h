/****************************************************************
 * @file: 	Chassis_Task.h
 * @author: Shiki
 * @date:	2025.9.26
 * @brief:	2026赛季哨兵全向轮底盘任务，存放底盘的各种控制参数的宏定义
 * @attention:
 ******************************************************************/
#ifndef _CHASSIS_TASK
#define _CHASSIS_TASK

#include "struct_typedef.h"
#include "pid.h"

// 量纲转换参数
#define PI 3.141592f
#define SQRT2 1.4142135f
#define M_PER_SEC_TO_RPM 1934.66f // m/s转rpm(注意，与麦轮半径和轮电机减速比有关)公式为 60*MOTOR_REDUCTION_RATIO/（2*pi*WHEEL_RADIUS)
#define DEGREE_TO_RAD 0.0172532f //  pi/180
#define RAD_TO_DEGREE 57.295779f
#define DM6006_ENC_TO_DEGREE 0.021972f //  360/16384

// 底盘运动学解算相关参数
#define MOTOR_DISTANCE_TO_CENTER 0.3008f // 轮与地面的接触点到车体中心的距离
#define MOTOR_DISTANCE_WIDTH 0.425395f // 底盘较短的轮距
#define MOTOR_DISTANCE_LENGTH 0.425395f // 底盘较长的轮距
#define WHEEL_RADIUS 0.077f  //轮半径
#define MOTOR_REDUCTION_RATIO 15.6f  // 轮电机减速比
#define CHASSIS_FOLLOW_GIMBAL_BACK_ZERO   70.0f		//底盘跟随云台时的后零点，单位：度
#define CHASSIS_FOLLOW_GIMBAL_RIGHT_ZERO	160.0f 	// 底盘跟随云台时的右零? 48.52
#define CHASSIS_FOLLOW_GIMBAL_LEFT_ZERO   250.0f	 	// 底盘跟随云台时的左零点?
#define CHASSIS_FOLLOW_GIMBAL_ZERO		   340.0f    // 底盘跟随云台时的零点，同时也是小陀螺模式下底盘vx(前进)正方向 295.04 195
//338.786285 228
#define CHASSIS_FOLLOW_GIMBAL_FOLD_ZERO     201.175644f   // 大pitch折叠时，底盘跟随云台时的yaw零点，单位：度 139.98
//201.175644
//小陀螺相关参数
#define ROTATE_WZ_MAX 12.0  // 小陀螺正向速度,最高速，单位：rad/s
#define ROTATE_WZ_ABOVE_HIGH 10.0f // 小陀螺正向速度,高速，单位：rad/s
#define ROTATE_WZ_HIGH 7.0f // 小陀螺正向速度,中高速，单位：rad/s
#define ROTATE_WZ_MEDIUM -5.0 // 小陀螺反向速度，中速
#define ROTATE_WZ_LOW 3.0f  // 小陀螺正向速度,低速，单位：rad/s
#define ROTATE_WZ_MIN 0.0 // 小陀螺模式，但不转，在导航模式下省功率
#define ROTATE_SAVE_ENERGY 0.3f     // 哨兵未被弹丸击打时将目标小陀螺转速乘以此系数，达到低速小陀螺省功率的效果
#define ROTATE_MOVE_FF_HIGH_SPEED 0.04f // 高速小陀螺模式下的前馈系数
#define ROTATE_MOVE_FF_LOW_SPEED 0.02f  //低速率小陀螺模式下的前馈系数
#define NAV_MAX_SPEED (4.0f * M_PER_SEC_TO_RPM)   // 导航模式下底盘最大速度，单位m/s * (m/s转rpm)

//底盘控制参数（pid,前馈）
#define WHEEL_MOTOR_SPEED_PID_KP 15.0f      
#define WHEEL_MOTOR_SPEED_PID_KI 0.002f     
#define WHEEL_MOTOR_SPEED_PID_KD 0.0f
#define WHEEL_MOTOR_SPEED_PID_MAX_OUT 16000.0f
#define WHEEL_MOTOR_SPEED_PID_MAX_IOUT 0.0f//1000.0f
#define WHEEL_MOTOR_CURRENT_FF 5.0f // 轮电机电流前馈系数

#define CHASSIS_FOLLOW_GIMBAL_PID_KP 90.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KI 0.0005f
#define CHASSIS_FOLLOW_GIMBAL_PID_KD 80.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT 20000.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT 450.0f

#define NAV_CHASSIS_FOLLOW_GIMBAL_PID_KP 150.0f
#define NAV_CHASSIS_FOLLOW_GIMBAL_PID_KI 0.01f
#define NAV_CHASSIS_FOLLOW_GIMBAL_PID_KD 60.0f
#define NAV_CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT 20000.0f
#define NAV_CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT 450.0f

#define BUFFER_ENERGY_PID_KP 2.5f
#define BUFFER_ENERGY_PID_KI 0.02f
#define BUFFER_ENERGY_PID_KD 0.0f
#define BUFFER_ENERGY_PID_MAX_OUT 30.0f
#define BUFFER_ENERGY_PID_MAX_IOUT 30.0f

typedef struct // 上板传下来的导航相关数据
{
    fp32 vx;
    fp32 vy;
    uint8_t chassis_target_mode;
    uint8_t updownhill_state;
    uint8_t health_state;
    uint8_t buffer_energy_remain;
    uint8_t referee_power_limit;
    uint8_t total_ernergy_remain;
    uint8_t game_start;
    float pass_tunnel_yaw_angle;
    uint8_t is_arrival_point;
} nav_ctrl_t;

typedef enum
{
	IS_TRANSFORM = 0,	// 是否正在转换大pitch状态
    FOLD,    		// 大pitch完成折叠
    STRETCH,       	// 大pitch完成展开
} big_pitch_state_t;

extern nav_ctrl_t nav_ctrl;
extern big_pitch_state_t big_pitch_state;
extern float imu_yaw;
extern float INS_yaw;

/************************全向轮麦轮布局索引***************************/
typedef enum
{
    WHEEL_MOTOR_BL = 0, // 左后
    WHEEL_MOTOR_BR = 1, // 右后
    WHEEL_MOTOR_FR = 2, // 右前
    WHEEL_MOTOR_FL = 3  // 左前
} wheel_motor_index_t;

void Chassis_Task(void const *argument);

#endif
