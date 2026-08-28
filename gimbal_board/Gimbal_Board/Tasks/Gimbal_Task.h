/****************************************************************
 * @file: 	Gimbal_Task.h
 * @author: Shiki
 * @date:	2025.10.5
 * @brief:	2026赛季哨兵云台任务,此文件存放云台控制参数的宏定义
 * @attention:
 ******************************************************************/
#ifndef _GIMBAL_TASK
#define _GIMBAL_TASK

#include "struct_typedef.h"
/****************************************量纲转换*******************************************************/
#define DEGREE_TO_RAD 0.0172532f //  pi/180
#define RAD_TO_DEGREE 57.295779f
#define GM6020_ENC_TO_DEGREE 0.043945f //  360/8192
/****************************************小pitch重力补偿参数*******************************************************/
#define PITCH_MOTOR_GRAVITY_STATIC_COMPENSATE (0) // 用于补偿重力，pitch轴质心与转轴的连线与地面平行时抵消重力所需的力矩，单位是发给6020电机的目标电流
#define PITCH_CENTROID_OFFSET_ANGLE 0.0f // 补偿pitch的INS_angle
/****************************************小yaw重力补偿参数*******************************************************/
#define SMALL_YAW_MOTOR_GRAVITY_STATIC_COMPENSATE (4050) // 用于补偿重力，yaw轴质心与转轴的连线与地面平行时抵消重力所需的力矩，单位是发给6020电机的目标电流
#define SMALL_YAW_ROLL_CENTROID_OFFSET_ANGLE 0.0f // 补偿yaw的roll  20.5 1500
/**************************************************PID,前馈系数************************************************************************/
#define BIG_YAW_MOTOR_SPEED_PID_KP 0.07f
#define BIG_YAW_MOTOR_SPEED_PID_KI 0.0002f // 80.0f
#define BIG_YAW_MOTOR_SPEED_PID_KD 0.0f
#define BIG_YAW_MOTOR_SPEED_PID_MAX_OUT 11.0f
#define BIG_YAW_MOTOR_SPEED_PID_MAX_IOUT 0.0f
#define BIG_YAW_MOTOR_SPEED_FF 5.0f //5.0
#define BIG_YAW_MOTOR_CURRENT_FF 0.08f //0.02
#define CHASSIS_FRICTION_COMPENSATE_COEFF 0.12f // 相对于底盘的底盘摩擦补偿// debug

#define BIG_YAW_MOTOR_NAV_ANGLE_PID_KP 20.0f
#define BIG_YAW_MOTOR_NAV_ANGLE_PID_KI 0.002f
#define BIG_YAW_MOTOR_NAV_ANGLE_PID_KD 50.0f
#define BIG_YAW_MOTOR_NAV_ANGLE_PID_MAX_OUT 150.0f
#define BIG_YAW_MOTOR_NAV_ANGLE_PID_MAX_IOUT 5.0f

#define BIG_YAW_MOTOR_FOLLOW_SMALL_YAW_PID_KP 12.0f
#define BIG_YAW_MOTOR_FOLLOW_SMALL_YAW_PID_KI 0.002f
#define BIG_YAW_MOTOR_FOLLOW_SMALL_YAW_PID_KD 50.0f//100.0f
#define BIG_YAW_MOTOR_FOLLOW_SMALL_YAW_PID_MAX_OUT 1200.0f
#define BIG_YAW_MOTOR_FOLLOW_SMALL_YAW_PID_MAX_IOUT 10.0f

#define BIG_YAW_MOTOR_OMNI_PID_KP 9.0f //全向感知pid
#define BIG_YAW_MOTOR_OMNI_PID_KI 0.002f
#define BIG_YAW_MOTOR_OMNI_PID_KD 50.0f
#define BIG_YAW_MOTOR_OMNI_PID_MAX_OUT 1500.0f
#define BIG_YAW_MOTOR_OMNI_PID_MAX_IOUT 10.0f

#define BIG_YAW_MOTOR_AUTO_AIM_PID_KP 5.0f
#define BIG_YAW_MOTOR_AUTO_AIM_PID_KI 0.0f
#define BIG_YAW_MOTOR_AUTO_AIM_PID_KD 2.0f
#define BIG_YAW_MOTOR_AUTO_AIM_PID_MAX_OUT 120.0f
#define BIG_YAW_MOTOR_AUTO_AIM_PID_MAX_IOUT 0.0f

#define SMALL_YAW_MOTOR_NORMAL_SPEED_PID_KP 80.0f //200
#define SMALL_YAW_MOTOR_NORMAL_SPEED_PID_KI 0.001f 
#define SMALL_YAW_MOTOR_NORMAL_SPEED_PID_KD 15.0f

#define SMALL_YAW_MOTOR_RC_SPEED_PID_KP 50.0f // 遥控器控制的时候p改小，防止p轴震
#define SMALL_YAW_MOTOR_RC_SPEED_PID_KI 0.001f
#define SMALL_YAW_MOTOR_RC_SPEED_PID_KD 10.0f

#define SMALL_YAW_MOTOR_SPEED_PID_MAX_OUT 16000.0f
#define SMALL_YAW_MOTOR_SPEED_PID_MAX_IOUT 1000.0f
#define SMALL_YAW_MOTOR_MPC_SPEED_FF 0.8f         
#define SMALL_YAW_MOTOR_ANGLE_ERROR_SPEED_FF 20.0f // 40
#define SMALL_YAW_MOTOR_MPC_CURRENT_FF 80.0f //40
#define SMALL_YAW_MOTOR_SPEED_ERROR_CURRENT_FF 20.0f // 40

#define SMALL_YAW_MOTOR_ANGLE_PID_KP 15.0f
#define SMALL_YAW_MOTOR_ANGLE_PID_KI 0.0f
#define SMALL_YAW_MOTOR_ANGLE_PID_KD 3.0f  //20
#define SMALL_YAW_MOTOR_ANGLE_PID_MAX_OUT 2000.0f
#define SMALL_YAW_MOTOR_ANGLE_PID_MAX_IOUT 100.0f

#define SMALL_YAW_MOTOR_AUTO_AIM_PID_KP 60.0f
#define SMALL_YAW_MOTOR_AUTO_AIM_PID_KI 0.3f
#define SMALL_YAW_MOTOR_AUTO_AIM_PID_KD 100.0f
#define SMALL_YAW_MOTOR_AUTO_AIM_PID_MAX_OUT 2000.0f
#define SMALL_YAW_MOTOR_AUTO_AIM_PID_MAX_IOUT 50.0f

#define PITCH_MOTOR_SPEED_PID_KP 80.0f//110.0f
#define PITCH_MOTOR_SPEED_PID_KI 0.0008f
#define PITCH_MOTOR_SPEED_PID_KD 0.0f
#define PITCH_MOTOR_SPEED_PID_MAX_OUT 16000.0f
#define PITCH_MOTOR_SPEED_PID_MAX_IOUT 100.0f
#define PITCH_MOTOR_MPC_SPEED_FF 0.8f
#define PITCH_MOTOR_ANGLE_ERROR_SPEED_FF 5.0f   
#define PITCH_MOTOR_MPC_CURRENT_FF 80.0f         
#define PITCH_MOTOR_SPEED_ERROR_CURRENT_FF 10.0f 

#define PITCH_MOTOR_ANGLE_PID_KP 33.0f // 0.2f
#define PITCH_MOTOR_ANGLE_PID_KI 0.0f
#define PITCH_MOTOR_ANGLE_PID_KD 10.0f
#define PITCH_MOTOR_ANGLE_PID_MAX_OUT 2000.0f
#define PITCH_MOTOR_ANGLE_PID_MAX_IOUT 0.0f

#define PITCH_MOTOR_AUTO_AIM_PID_KP 38.0f//65.0f
#define PITCH_MOTOR_AUTO_AIM_PID_KI 0.13f // 0.0005f
#define PITCH_MOTOR_AUTO_AIM_PID_KD 100.0f
#define PITCH_MOTOR_AUTO_AIM_PID_MAX_OUT 2000.0f
#define PITCH_MOTOR_AUTO_AIM_PID_MAX_IOUT 50.0f
/****************************************云台零点，限位，电机运动参数*******************************************************/
#define SMALL_YAW_MIDDLE_ENC_ZERO (4116) // 小yaw轴中间位置编码器值，作为大yaw轴跟随小yaw轴时的参考零点，记得加-号

#define SMALL_YAW_NAV_SEEK_ECD_MAX 4344 //导航索敌模式搜索角度最大值,为小yaw电机编码器值  
#define SMALL_YAW_NAV_SEEK_ECD_MIN 3858 //导航索敌模式搜索角度最小值，为小yaw电机编码器值减去8192（跟安装位置有关，索敌时电机活动范围越过编码器零点了）
#define SMALL_YAW_NAV_SEEK_STEP 0.16 //导航索敌模式下小yaw轴每次调整的角度步进，单位：度

#define SMALL_YAW_HIT_OUTPOST_ECD_MAX 4344 //冲家巡航模式搜索角度最大值
#define SMALL_YAW_HIT_OUTPOST_ECD_MIN 3858 //冲家巡航模式搜索角度最小值
#define SMALL_YAW_HIT_OUTPOST_STEP 0.04 //冲家巡航模式下小yaw轴每次调整的角度步进，速度变小

#define PITCH_ECD_ANGLE_MAX (2570 * GM6020_ENC_TO_DEGREE) // pitch轴机械限位最大角度，用编码器值标定 2670
#define PITCH_ECD_ANGLE_MIN (6000 * GM6020_ENC_TO_DEGREE) // pitch轴电子限位最小角度，用编码器值标定 
#define PITCH_MACHINE_UP_LIMIT (5824 * GM6020_ENC_TO_DEGREE) //机械上限位  5824
//#define PITCH_ECD_ANGLE_MAX (MF6015_ECD_ANGLE_MAX * MF6015_ENC_TO_DEGREE) // pitch轴电子限位最大角度，用编码器值标定
//#define PITCH_ECD_ANGLE_MIN (MF6015_ECD_ANGLE_MIN * MF6015_ENC_TO_DEGREE) // pitch轴电子限位最小角度，用编码器值标定

#define PITCH_NAV_SEEK_ENEMY_ANGLE_MAX 28.0f 
#define PITCH_NAV_SEEK_ENEMY_ANGLE_MIN -8.0f 
#define PITCH_NAV_SEEK_ENEMY_STEP 0.08f 
#define PITCH_NAV_SEEK_OUTPOST_ANGLE_MAX -5.0f    
#define PITCH_NAV_SEEK_OUTPOST_ANGLE_MIN -22.0f
#define PITCH_NAV_SEEK_OUTPOST_STEP 0.04f
#define PITCH_UPLAND_NAV_SEEK_OUTPOST_ANGLE_MAX -5.0f//-22.0f
#define PITCH_UPLAND_NAV_SEEK_OUTPOST_ANGLE_MIN -26.0f//-42.0f
#define PITCH_UPLAND_NAV_SEEK_OUTPOST_STEP 0.04f

#define CHASSIS_FOLLOW_GIMBAL_ZERO		160.0f    // 底盘跟随云台时的零点
#define CHASSIS_FOLLOW_GIMBAL_FOLD_ZERO 201.175644f  // 大pitch折叠时，底盘跟随云台时的yaw零点，单位：度 139.98

#define BIG_YAW_AUTOAIM_STOP_RANGE 6.0f // 大yaw轴自瞄死区，单位：度
#define BIG_YAW_AUTOAIM_SLOW_FOLLOW_RANGE 15.0f // 大yaw轴自瞄缓慢跟随范围，单位：度

#define REMOTE_CONTROL_YAW_MAX_SPEED 5.0f  //rad/s
#define REMOTE_CONTROL_PITCH_MAX_SPEED 5.0f  //rad/s

#define PITCH_NAV_RUSH_HOME_ANGLE -3.0f //冲家巡航模式下pitch轴的定值目标角度
#define PITCH_HIT_ENERGY_MECHANISM_ANGLE 15.0f //击打能量机关模式下pitch轴的定值目标角度
// ============== 大Pitch DM4340 PID参数 ==============
#define BIG_PITCH_SPEED_KP        0.1f
#define BIG_PITCH_SPEED_KI        0.0001f
#define BIG_PITCH_SPEED_KD        0.0f
#define BIG_PITCH_SPEED_MAX_OUT   13.0f
#define BIG_PITCH_SPEED_MAX_IOUT  0.1f

#define BIG_PITCH_ANGLE_KP        20.0f
#define BIG_PITCH_ANGLE_KI        0.0f
#define BIG_PITCH_ANGLE_KD        10.0f
#define BIG_PITCH_ANGLE_MAX_OUT   150.0f
#define BIG_PITCH_ANGLE_MAX_IOUT  0.0f

#define BIG_PITCH_ANGLE_MAX       (BIG_PITCH_STRETCH_ANGLE - 22.0f)   // 展开限位
#define BIG_PITCH_ANGLE_MIN       (BIG_PITCH_FOLD_ANGLE + 11.0f)   // 折叠限位
#define BIG_PITCH_FOLD_ANGLE      15.5f   // 折叠角度
#define BIG_PITCH_STRETCH_ANGLE   102.0f   // 展开角度
// ============== 小Pitch MF6015 编码器配置 ==============
#define MF6015_ENC_RESOLUTION     65535   // 16位编码器，满量程
#define MF6015_ENC_TO_DEGREE     (360.0f / MF6015_ENC_RESOLUTION)  // 编码器角度转度数系数

// 跳变阈值：编码器零点附近和量程边界的跳变处理边界（电机实际编码器，非角度值）
#define MF6015_ECD_ANGLE_MAX     60200    // 编码器上限阈值
#define MF6015_ECD_ANGLE_MIN     18900    // 编码器下限阈值

extern void Big_Pitch_Motor_Control(void);
extern uint8_t get_big_pitch_state(void);
extern float Find_Yaw_Min_Angle(float target, float current);

void Gimbal_Task(void const *argument);

#endif
