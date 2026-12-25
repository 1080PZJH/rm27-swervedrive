#ifndef CHASSIS_H
#define CHASSIS_H

// EmberProbe调试镜像结构体:下标统一[0=lf,1=rf,2=lb,3=rb],每周期由DebugUpdate同步
typedef struct
{
    float kp, ki, kd, mo, il, lpf; // PID增益/输出限幅/积分限幅/输出低通RC
} ChassisPid_s;

typedef struct
{
    ChassisPid_s ang, spd;
} ChassisSteerPid_s;

typedef struct
{
    float ref[4];   // 角度环目标(deg)
    float meas[4];  // 角度环反馈(deg, MA600连续角)
    float err[4];   // 角度环误差(deg)
    float aout[4];  // 角度环输出=速度环目标(deg/s)
    float smeas[4]; // 速度环反馈(deg/s)
    float sout[4];  // 速度环输出=电流指令(满量程16384)
    float cur[4];   // 实际电流反馈
    float ma600[4]; // MA600原始单圈角(deg,0~360),标定steer_center_deg用
    float dir[4];   // 角度环输出方向极性(1/-1),属于接线属性可在线修改
    float cent;     // 回正状态 1=进行中 0=已结束
    ChassisSteerPid_s pid;
} ChassisSteerDbg_s;

typedef struct
{
    float ref[4];  // 速度环参考
    float meas[4]; // 速度环反馈
    float out[4];  // 速度环输出
    ChassisPid_s spd; // 四轮共用速度环PID参数
} ChassisWheelDbg_s;

typedef struct
{
    float off; // 跟随偏角反馈(rad,含符号)
    float out; // 跟随PID输出(=wz参考,rad/s)
    ChassisPid_s pid; // 跟随云台PID参数(在线可调)
} ChassisFollowDbg_s;

typedef struct
{
    ChassisSteerDbg_s st;
    ChassisWheelDbg_s wh;
    ChassisFollowDbg_s flw;
} ChassisDbg_s;

extern volatile ChassisDbg_s dbg_c;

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
