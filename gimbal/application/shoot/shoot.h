#ifndef SHOOT_H
#define SHOOT_H

// EmberProbe调试镜像结构体(堆指针无法被采样工具解引用,集中到一个结构体便于连续读取)
typedef struct
{
    float kp, ki, kd, mo, il; // PID增益/输出限幅/积分限幅
} ShootPid_s;

typedef struct
{
    float ref;   // 速度参考(angle per sec)
    float lspd;  // 左摩擦轮实际角速度(度/秒)
    float rspd;  // 右摩擦轮实际角速度(度/秒)
    float out;   // 速度环输出
    float stop;  // 使能状态
    ShootPid_s spd; // 速度环PID参数
} ShootFrDbg_s;

typedef struct
{
    float ref;   // 最外层闭环参考(速度环:deg/s,角度环:deg)
    float spd;   // 实际角速度(度/秒)
    float tang;  // 多圈总角度(度)
    float out;   // 速度环输出
    float stop;  // 使能状态
    float cur;   // 拨盘转矩电流(A)
    ShootPid_s spd_pid; // 速度环PID参数
    ShootPid_s ang_pid; // 角度环PID参数
} ShootLdDbg_s;

typedef struct
{
    float mode;  // shoot_mode
    float fmode; // friction_mode
    float lmode; // load_mode
    float bspd;  // bullet_speed
    float rate;  // shoot_rate(Hz)
    float jam;   // 卡弹状态(0常规/1嫌疑/2确认/3处理)
    ShootFrDbg_s fr;
    ShootLdDbg_s ld;
} ShootDbg_s;

extern volatile ShootDbg_s dbg_shoot;

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

#endif // SHOOT_H