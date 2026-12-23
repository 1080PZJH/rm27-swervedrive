#ifndef FOLD_H
#define FOLD_H

#include "bsp_can.h"
#include "motor_def.h"

// EmberProbe调试镜像:堆指针(fold_motor)无法被采样工具解引用,
// 所有镜像集中到结构体dbg_fold,EmberProbe添加dbg_fold一个变量即可连续读取全部成员,
// PID参数由FoldTask每周期写回电机,修改后下一周期生效
typedef struct
{
    float target; // 斜坡轨迹目标角(rad)
    float ref;    // 当前下发参考(rad,斜坡中间值)
    float ang;    // 电机position反馈(rad)
    float spd;    // 电机velocity反馈(rad/s)
    float aout;   // 角度环PID输出(=力矩指令,N·m)
    float tq;     // 电机实际力矩反馈(N·m)
    float kp, ki, kd; // 角度环PID增益
    float mo, il; // 角度环输出限幅/积分限幅
    Motor_Working_Type_e stop; // 使能状态
} FoldDbg_s;

extern volatile FoldDbg_s dbg_fold;

/**
 * @brief 折叠机构初始化,会被RobotInit()调用
 *
 */
void FoldInit();

/**
 * @brief 折叠机构任务
 *
 */
void FoldTask();

#endif // FOLD_H
