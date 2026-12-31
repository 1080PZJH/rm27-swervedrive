#ifndef GIMBAL_H
#define GIMBAL_H

#include "bsp_can.h"
#include "motor_def.h"

// EmberProbe调试镜像:堆指针(pitch_motor/gimba_IMU_data)无法被采样工具解引用,
// 所有镜像集中到静态结构体dbg,EmberProbe添加dbg一个变量即可连续读取全部成员(减少读取次数),
// 成员名用缩写避免显示不全;角度/误差用度、角速度用rad/s,便于观察
typedef struct
{
    float kp, ki, kd, mo, il; // PID增益/输出限幅/积分限幅
} DbgPid_s;

typedef struct
{
    DbgPid_s ang, spd;
} DbgPidSet_s;

typedef struct
{
    DbgPidSet_s m, a; // 手控/自瞄两套
} DbgPidDual_s;

typedef struct
{
    float ref;   // 角度环参考(度)
    float gyro;  // IMU Gyro[0](rad/s)
    float out;   // 速度环PID输出(力矩指令)
    float tq;    // 电机实际力矩反馈
    float err;   // 速度环误差(°/s)
    float it;    // 速度环积分项
    float ang;   // IMU Pitch(度)
    float aerr;  // 角度环误差(度)
    float aout;  // 角度环输出(=速度环参考,rad/s)
    float ffk;   // 重力前馈增益(N·m),在线可调,静止时调到out均值≈0
    float ff;    // 重力前馈实际输出力矩(N·m)
    Motor_Working_Type_e stop; // 使能状态
    DbgPidDual_s pid;
} DbgPitch_s;

typedef struct
{
    float ref;   // 角度环参考(手控=偏角死区钳位后的归中目标偏角rad;自瞄锁位=保持角绝对角rad)
    float gyro;  // IMU Gyro[2](rad/s),仅观察用;速度环反馈是DM编码器velocity
    float fdb;   // 速度环速度反馈(=DM编码器velocity,rad/s)
    float out;   // 速度环输出(力矩指令,N·m)
    float gz;    // 底盘回传自旋角速度(rad/s,仅ROTATE模式透传)
    float sff;   // 自旋前馈实际叠加值(rad/s)
    float ang;   // IMU YawTotalAngle(rad),仅观察用(世界系,上电零点任意,与折叠目标无关)
    float pos;   // 大yaw连续展开角(rad,模2π=物理角,已处理±12.5回绕),折叠目标FOLD_BIG_YAW_POS_RAD按此核对
    float rel;   // 小yaw编码器相对偏角(rad),手控归中环角度反馈;自瞄锁位时角度反馈改为pos
    float ff;    // 大yaw力矩前馈到小yaw输出的电压值
    float ffk;   // 前馈系数(电压/N·m),0起调,在线整定
    float aout;  // 角度环输出(=速度参考,rad/s)
    float cur;   // 实际力矩反馈(N·m)
    float cref;  // 归中/锁位参考(手控=偏角死区钳位rad;自瞄锁位=保持角H绝对角rad)
    Motor_Working_Type_e stop; // 使能状态
    DbgPidSet_s pid;
} DbgYawBig_s;

typedef struct
{
    float ref;   // 角度环参考(度)
    float ang;   // IMU多圈角(度)
    float aerr;  // 角度环误差(度)=ref-ang
    float gyro;  // IMU角速度(rad/s,低通滤波后,速度环实际反馈)
    float graw;  // IMU角速度原始值(rad/s,未滤波)
    float aout;  // 角度环输出(=速度参考,rad/s)
    float out;   // 速度环输出(电压指令,上限20000)
    float it;    // 速度环积分项(观察静摩擦突破:憋住时持续增长,起步后回落)
    float ecd;   // 小yaw编码器原始值(0~8191),用于标定YAW_SMALL_CENTER_ECD
    float ff;    // 实际叠加到速度环参考的角速度前馈(rad/s)
    float ffk;   // 角速度前馈系数(0起调,0=关闭),在线整定
    float lpfk;  // 参考微分低通系数(0.3≈13.6Hz)
    float lim;   // 参考微分限幅(rad/s),防换目标阶跃尖峰
    float glpfk; // 角速度反馈一阶低通系数(0.3≈68Hz)
    DbgPidDual_s pid;
} DbgYawSmall_s;

typedef struct
{
    DbgPitch_s p;
    DbgYawBig_s yb;
    DbgYawSmall_s ys;
} Dbg_s;

extern volatile Dbg_s dbg;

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

/**
 * @brief 云台IMU反馈缓冲1kHz刷新(带方向系数换算写入统一缓冲,供电机闭环读取)
 *        须在MotorControlTask()之前调用,保证本拍闭环使用最新解算
 */
void GimbalFeedbackUpdate();

/**
 * @brief 云台前馈统一更新(pitch重力前馈+大yaw→小yaw解耦前馈),1kHz调用
 *        须在MotorControlTask()(DMMotorControl)之后调用,否则使用上一拍数据
 */
void GimbalFeedforwardUpdate();

/**
 * @brief 大yaw归中环/自瞄锁位参考更新:手控用偏角死区钳位;自瞄用DM编码器连续角位置锁位(死区内保持角冻结,超死区拉回边界)
 * @return 大yaw角度环参考(rad)
 */
float YawBigCenterRefUpdate(void);

/**
 * @brief 小yaw角速度前馈更新(自瞄直通视觉目标角速度,手动用参考数值微分+限幅+低通)
 */
void YawSmallSpeedFFUpdate(void);

/**
 * @brief 大yaw DM position连续展开角更新(按±12.5/25rad回绕展开),在1kHz的GimbalFeedbackUpdate中调用
 * @return 连续展开角(rad),模2π即真实物理角
 */
float YawBigPosContUpdate(void);

/**
 * @brief 云台回传反馈数据更新(IMU姿态+大yaw连续角折算0~360°单圈角)
 */
void GimbalFeedbackDataUpdate(void);

/**
 * @brief 小yaw/pitch PID参数写回:手控/自瞄两套按vision_aim逐周期选择,切换沿清积分项
 */
void GimbalPIDApply(void);

#endif // GIMBAL_H