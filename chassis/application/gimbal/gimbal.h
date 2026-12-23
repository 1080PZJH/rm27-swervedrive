#ifndef GIMBAL_H
#define GIMBAL_H

#include "bsp_can.h"
#include "motor_def.h"

// EmberProbe调试镜像:堆指针无法被采样工具解引用,镜像集中到结构体dbg_g便于连续读取,
// 成员名缩写;PID参数每周期写回电机实例,修改后下一周期生效
typedef struct
{
    float kp, ki, kd, mo, il; // PID增益/输出限幅/积分限幅
} CGDbgPid_s;

typedef struct
{
    CGDbgPid_s ang, spd;
} CGDbgPidSet_s;

typedef struct
{
    float ref;   // 速度环参考值
    float gyro;  // IMU Gyro[0] 速度反馈
    float out;   // 速度环PID输出(力矩指令)
    float tq;    // 电机实际力矩反馈
    float err;   // 速度环误差
    float it;    // 速度环积分项
    float ang;   // IMU Pitch角度
    float aerr;  // 角度环误差(rad)
    float aout;  // 角度环输出(=速度环参考,rad/s)
    float ffk;   // 重力前馈增益(N·m),在线可调,静止时调到out均值≈0
    Motor_Working_Type_e stop; // 使能状态
    CGDbgPidSet_s pid;
} CGDbgPitch_s;

typedef struct
{
    float ref;   // 速度环参考(rad/s,单环调试时=摇杆直接映射)
    float gyro;  // IMU Gyro[2] 速度反馈(rad/s)
    float out;   // 速度环输出(电压指令)
    float ang;   // IMU YawTotalAngle(rad)
    float cur;   // 实际电流反馈
    Motor_Working_Type_e stop; // 使能状态
    CGDbgPidSet_s pid;
} CGDbgYaw_s;

typedef struct
{
    CGDbgPitch_s p;
    CGDbgYaw_s y;
} CGDbg_s;

extern volatile CGDbg_s dbg_g;

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();

#endif // GIMBAL_H