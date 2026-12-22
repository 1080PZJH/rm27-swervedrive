/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
// #define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
#define GIMBAL_BOARD  //云台板

#define VISION_USE_VCP   // 使用USB虚拟串口(CDC Bulk直连,talos自瞄协议)发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据(seasky协议,保留旧路径)

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数(大yaw为DM4310,1:1直驱无减速,反馈为弧度制position(±12.5rad多圈),电机轴=输出轴,单圈角度在gimbal.c归一化到0-360°)
#define YAW_CHASSIS_ALIGN_RAD (2.8418f) // 云台指向车头时DM4310的position读数(rad,1:1下电机轴读数即输出轴角度);拆除皮带后机械零位可能移动,按"枪管对车头姿态上电、offset_angle≈0"重新核对
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时的电机编码器值(6020模板保留,当前未使用;pitch实际用IMU反馈,软件限位见PITCH_ANGLE_MAX/MIN)
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 45    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 8            // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 427              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 427             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 55            // 轮子半径(mm,若此处填的是直径,下面的WHEEL_RADIUS_M需再除2)
/* 3508去减速箱+自制减速箱,编码器量测的是转子速度,故需按减速比换算到输出轴 */
#define REDUCTION_RATIO_WHEEL 15.8f // 驱动轮减速比(自制减速箱)
#define REDUCTION_RATIO_STEER 8.0f  // 舵向电机减速比(自制减速箱),MA600装在输出轴上量绝对角

/* 步骤0:底盘控制量全链路统一单位 vx/vy为m/s,wz为rad/s,轮电机参考为转子rad/s(与speed_aps同量纲) */
#define MAX_CHASSIS_V_MPS 3.5f    // 摇杆满杆/键盘单键对应的最大平移速度
#define MAX_CHASSIS_WZ_RADPS 4.0f // 底盘旋转角速度上限,小陀螺转速与跟随输出共用此限幅
#define CHASSIS_FOLLOW_WZ_KP 2.0f // 跟随模式增益:wz = -K * offset_rad * |offset_rad|

#define GYRO2GIMBAL_DIR_YAW_BIG -1 // 大yaw的陀螺仪方向系数,1为相同,-1为相反(实测反馈符号反向后修正)
#define GYRO2GIMBAL_DIR_PITCH   -1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL    -1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

#define GYRO2GIMBAL_DIR_YAW_SMALL 1 // 小yaw的陀螺仪方向系数:若正反馈飞转(枪管持续加速转走)则改为-1,与大yaw独立验证

/* 视觉目标角方向系数:自瞄方向反了改这里,只作用于视觉换算(master_process),与反馈方向系数独立,不影响手动模式
 * 注意不要去翻GYRO2GIMBAL_DIR_*:那两个同时用于云台反馈换算(gimbal.c),翻了会正反馈飞转 */
#define VISION_TARGET_DIR_YAW   -1 // 自瞄水平方向反了(往目标相反方向转)→改-1
#define VISION_TARGET_DIR_PITCH 1 // 自瞄俯仰方向反了(该抬头时低头)→改-1

/* 大yaw归中环角度反馈=小yaw编码器相对偏角,参考=偏角的死区钳位:死区内跟随不出力,小yaw偏角超死区才拉回边界归中 */
/* 小yaw机械左右限位编码器值(0~8191):手动把枪管顶到左/右机械挡块,分别按dbg_yaw_small_ecd读数填入;
 * 中位YAW_SMALL_CENTER_ECD由两限位自动取中点算得,标定完限位即无需单独标中位 */
#define YAW_SMALL_LIMIT_LEFT_ECD  6437 // TODO: 左限位标定值(标定前临时等于旧中位7495,保证中位计算结果不变)
#define YAW_SMALL_LIMIT_RIGHT_ECD  271 // TODO: 右限位标定值(标定前临时等于旧中位7495,保证中位计算结果不变)
/* 中点=(左+右)/2;两限位跨过编码器0点回绕时(差值绝对值>4096)先整体平移一圈再取平均并对8192取模 */
#define YAW_SMALL_CENTER_ECD (((YAW_SMALL_LIMIT_LEFT_ECD - YAW_SMALL_LIMIT_RIGHT_ECD) > 4096 || \
                               (YAW_SMALL_LIMIT_LEFT_ECD - YAW_SMALL_LIMIT_RIGHT_ECD) < -4096) ? \
                              (((YAW_SMALL_LIMIT_LEFT_ECD + YAW_SMALL_LIMIT_RIGHT_ECD + 8192) / 2) % 8192) : \
                              ((YAW_SMALL_LIMIT_LEFT_ECD + YAW_SMALL_LIMIT_RIGHT_ECD) / 2))
#define YAW_BIG_REL2GIMBAL_DIR -1 // 相对偏角方向系数:偏角环参考为0,负反馈需取电机正方向反号;上电若大yaw朝偏角增大方向跑,改1
#define YAW_BIG_CENTER_DEADZONE (4.0f) // 度,大yaw归中死区:|小yaw偏角|小于此值大yaw不出归中力矩(仅速度环阻尼保持),超过才拉回死区边界;须远小于小yaw机械行程
#define YAW_BIG_CENTER_DEADZONE_AIM (35.0f) // 度,自瞄接管时的大yaw归中死区:自瞄时小yaw由视觉世界系闭环,大yaw无需频繁跟随归中,死区可放宽以减少大yaw抖动;按实际调参修改

// pitch软限位(IMU原始Pitch,度,dbg_pitch_angle直接可读,跨上电有效):raw窗口[PITCH_RAW_MIN,PITCH_RAW_MAX],
// 代码内取反到闭环帧(ref=-raw);实测方向:下挡块raw为正,上挡块为负
#define PITCH_RAW_MIN (-6.0f) // 上方向有机械挡块(raw≈-32.2),留2°余量
#define PITCH_RAW_MAX (30.2f)   // 下方向无机械挡块,9.2为期望的软件限位值(防止枪管下压过低)

// 折叠机构参数(电机角度闭环;实测DM上电时以"单圈绝对角"初始化读数,会话内多圈累计,
// 上电锚点随上电位姿整体平移约一圈(展开位上电:展开-2.08/折叠-4.2;折叠位上电:折叠+2.0/展开+4.07),
// 故两个目标角不能写死,由fold.c在上电首帧反馈时按锚点识别上电位姿并动态标定)
#define FOLD_BOOT_UP_POS   (2.05558f) // 展开位上电时的单圈绝对读数(用于识别上电位姿,TODO:机构变动后重新核对)
#define FOLD_BOOT_DOWN_POS (-0.20161f)   // 折叠位上电时的单圈绝对读数(用于识别上电位姿,TODO:机构变动后重新核对)
// 折叠行程由两个上电锚点直接推得,锚点重测后自动更新,保证一致性:
// 锚点差=行程-2πk(两锚点跨过单圈回绕边界时k=1,差为负);行程恒为正且<π,差为负则加2π还原
#define FOLD_TRAVEL_RAD ((FOLD_BOOT_UP_POS - FOLD_BOOT_DOWN_POS) < 0 ? \
                         ((FOLD_BOOT_UP_POS - FOLD_BOOT_DOWN_POS) + 6.28319f) : \
                         (FOLD_BOOT_UP_POS - FOLD_BOOT_DOWN_POS))
#define FOLD_SPEED_RADPS 3.0f     // 折叠/展开过程fold电机角速度(rad/s),匀速斜坡限速;过大pitch闭环来不及补偿,云台无法保持水平

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 折叠模式设置
typedef enum
{
    FOLD_OFF = 0,  // 折叠机构零输入(停机)
    FOLD_UP,       // 展开
    FOLD_DOWN,     // 折叠
} fold_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
    uint8_t estop; // 遥控器急停标志:1=急停(轮毂和舵向全部断电),0=正常
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float pitch;
    float yaw_small;    // 小yaw角度参考(rad),IMU世界系角度闭环;大yaw由偏角归中环自行跟随,无参考
    float chassis_gz;   // 底盘自旋角速度(rad/s,底盘IMU Gyro[2]),仅CHASSIS_ROTATE模式非零,大yaw速度参考前馈用
    float pitch_torque; // DMpitch电机扭矩

    uint8_t vision_aim; // 视觉自瞄接管标志:1=自瞄接管云台(大yaw归中死区切换为YAW_BIG_CENTER_DEADZONE_AIM),0=手动
    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

// cmd发布的折叠控制数据,由fold订阅
typedef struct
{
    fold_mode_e fold_mode;
} Fold_Ctrl_Cmd_s;

// fold发布的反馈数据,由cmd订阅:折叠/展开过程中cmd强制pitch参考为水平,并据两个目标角判切换方向
typedef struct
{
    float fold_angle;         // fold电机当前角度(运动中为斜坡轨迹中间值,停机时为position反馈)
    float fold_up_ref;        // 动态标定的展开位置参考(rad,上电首帧锚点+行程推得)
    float fold_down_ref;      // 动态标定的折叠位置参考(rad)
    uint8_t fold_in_progress; // 1=折叠/展开运动中,0=到位或停机
} Fold_Upload_Data_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red
    float chassis_gz;            // 底盘IMU自旋角速度(rad/s,Gyro[2]),小陀螺时大yaw速度参考前馈用(双板字段顺序必须一致)

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
    float yaw_small_rel_angle; // 小yaw相对大yaw载体的偏角(rad),符号恒为"枪管沿DM正方向偏为负"(归中环负反馈稳定所决定,与大yaw单圈角约定相反),robot_cmd叠加进offset_angle时取反
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H