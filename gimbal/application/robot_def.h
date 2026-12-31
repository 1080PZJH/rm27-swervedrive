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
#define YAW_CHASSIS_ALIGN_RAD (3.33162f) // 云台指向车头时DM4310的position读数(rad,1:1下电机轴读数即输出轴角度);拆除皮带后机械零位可能移动,按"枪管对车头姿态上电、offset_angle≈0"重新核对
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 45    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 8             // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 427               // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 427              // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0     // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0     // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 55              // 轮子半径(mm,若此处填的是直径,下面的WHEEL_RADIUS_M需再除2)
/* 3508去减速箱+自制减速箱,编码器量测的是转子速度,故需按减速比换算到输出轴 */
#define REDUCTION_RATIO_WHEEL 15.8f  // 驱动轮减速比(自制减速箱)
#define REDUCTION_RATIO_STEER 8.0f   // 舵向电机减速比(自制减速箱),MA600装在输出轴上量绝对角

/* 步骤0:底盘控制量全链路统一单位 vx/vy为m/s,wz为rad/s,轮电机参考为转子rad/s(与speed_aps同量纲) */
#define MAX_CHASSIS_V_MPS 3.5f    // 摇杆满杆/键盘单键对应的最大平移速度
#define MAX_CHASSIS_WZ_RADPS 4.0f // 底盘旋转角速度上限,小陀螺转速与跟随输出共用此限幅
/* 跟随云台PID(实际生效值在底盘工程robot_def.h,此处副本保持同步):反馈偏角rad,输出wz rad/s */
#define CHASSIS_FOLLOW_WZ_KP   5.0f  // 比例增益
#define CHASSIS_FOLLOW_WZ_KI   0.0f  // 积分增益(克服舵轮低速死区)
#define CHASSIS_FOLLOW_WZ_KD   0.0f // 微分增益(微分先行阻尼)
#define CHASSIS_FOLLOW_WZ_ILIM 0.0f  // 积分限幅(rad/s)

/* IMU输出符号归一化:在ins_task.c的INS_Task输出端统一乘以这些系数,INS输出即为规范右手系(FLU:X前 Y左 Z上),
 * 下游(gimbal.c/robot_cmd.c/master_process.c)直接使用,不再各自乘±1;换IMU安装方式只改这里。
 * 规范定义:yaw俯视逆时针为正、pitch抬头为正、roll右侧向下为正,Gyro与欧拉角同帧同向。
 * 当前BMI088安装方向(相对枪管绕竖直轴转180°)实测:yaw已逆时针为正,pitch/roll及俯仰滚转角速度反号。
 * 验证方法:上电零力手掰枪管,看dbg_pitch_angle/dbg_yaw_small_angle(均已是规范帧):
 *   抬头→Pitch增大;俯视逆时针(左转)→YawTotalAngle增大;右侧下倾→Roll增大;对应轴角速度同号变化 */
#define IMU_SIGN_YAW    1  // Yaw/YawTotalAngle方向
#define IMU_SIGN_PITCH  1 // Pitch方向(抬头为正)
#define IMU_SIGN_ROLL  -1 // Roll方向(右侧向下为正)
#define IMU_SIGN_GX     1 // Gyro[0]方向(pitch轴角速度,抬头为正)
#define IMU_SIGN_GY    -1 // Gyro[1]方向(roll轴角速度,右侧向下为正)
#define IMU_SIGN_GZ     1  // Gyro[2]方向(yaw轴角速度,俯视逆时针为正)

/* 视觉发送(MCU->视觉)方向修正:仅作用于上报给视觉的IMU姿态/角速度,不影响云台闭环与内部IMU规范帧。
 * 视觉侧pitch轴与云台规范帧相反,故上报时取反;pitch角速度同号取反,保证视觉端角度与角速度自洽 */
#define VISION_SEND_IMU_PITCH_SIGN (-1) // 上报视觉pitch角度/角速度方向系数(1不反,-1取反)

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
#define YAW_BIG_REL2GIMBAL_DIR -1           // 相对偏角方向系数:偏角环参考为0,负反馈需取电机正方向反号;上电若大yaw朝偏角增大方向跑,改1
#define YAW_BIG_CENTER_DEADZONE (1.5f)      // 度,大yaw归中死区:|小yaw偏角|小于此值大yaw不出归中力矩(仅速度环阻尼保持),超过才拉回死区边界;须远小于小yaw机械行程
#define YAW_BIG_CENTER_DEADZONE_AIM (35.0f) // 度,自瞄锁位死区:死区内大yaw用自身编码器位置闭环锁死不动,|小yaw偏角|超过此值才微调保持角把偏角拉回边界;须小于小yaw机械行程(约±44.5°)

// pitch软限位(规范IMU Pitch,度,抬头为正,dbg_pitch_angle直接可读,跨上电有效)
#define PITCH_LIMIT_UP_DEG   (30.f)   // 抬头上限
#define PITCH_LIMIT_DOWN_DEG (-7.f) // 低头下限

// 上电自动运动参数(先pitch后yaw依次在设定范围内往返,用于测试/演示)
#define AUTO_MOTION_ENABLE 0               // 1=上电自动启动往返运动,0=正常运行(只能填整数1或0)
#define AUTO_MOTION_PITCH_MIN_DEG (-6.8f)  // pitch下限(度,规范IMU Pitch,抬头为正)
#define AUTO_MOTION_PITCH_MAX_DEG (8.7f)   // pitch上限(度)
#define AUTO_MOTION_YAW_MIN_DEG   (-4.0f)  // yaw下限(度,小yaw世界系参考,上电零点为0)
#define AUTO_MOTION_YAW_MAX_DEG   (17.5f)  // yaw上限(度)
#define AUTO_MOTION_SPEED_RADPS   (0.012f)   // 参考角速度(rad/s)

// 折叠机构参数(电机角度闭环;实测DM上电时以"单圈绝对角"初始化读数,会话内多圈累计,
// 上电锚点随上电位姿整体平移约一圈(展开位上电:展开-2.08/折叠-4.2;折叠位上电:折叠+2.0/展开+4.07),
// 故两个目标角不能写死,由fold.c在上电首帧反馈时按锚点识别上电位姿并动态标定)
#define FOLD_BOOT_UP_POS   (1.91291f)  // 展开位上电时的单圈绝对读数(用于识别上电位姿,TODO:机构变动后重新核对)
#define FOLD_BOOT_DOWN_POS (-0.12401f) // 折叠位上电时的单圈绝对读数(用于识别上电位姿,TODO:机构变动后重新核对)
// 折叠行程由两个上电锚点直接推得,锚点重测后自动更新,保证一致性:
// 锚点差=行程-2πk(两锚点跨过单圈回绕边界时k=1,差为负);行程恒为正且<π,差为负则加2π还原
#define FOLD_TRAVEL_RAD ((FOLD_BOOT_UP_POS - FOLD_BOOT_DOWN_POS) < 0 ? \
                         ((FOLD_BOOT_UP_POS - FOLD_BOOT_DOWN_POS) + 6.28319f) : \
                         (FOLD_BOOT_UP_POS - FOLD_BOOT_DOWN_POS))
#define FOLD_SPEED_RADPS 1.5f // 折叠/展开过程fold电机角速度(rad/s),匀速斜坡限速;过大pitch闭环来不及补偿,云台无法保持水平

// 折叠前置准备参数:收到折叠(FOLD_DOWN)指令后,fold.c状态机依次执行
// 1)底盘跟随云台,直到|offset_angle|<FOLD_CHASSIS_ALIGN_TOL_DEG
// 2)小yaw推到左机械限位 + 大yaw转到FOLD_BIG_YAW_POS_RAD,两者都到位
// 3)fold电机才开始向折叠位运动;展开(FOLD_UP)不经过准备直接执行
#define FOLD_CHASSIS_ALIGN_TOL_DEG  (5.0f)  // 度,底盘跟随到位阈值(底盘跟随PID积分可消除低速死区残余偏角)
#define FOLD_BIG_YAW_POS_RAD        (4.12089f)  // TODO: 折叠准备时大yaw目标位置(DM4310 position读数,rad,与YAW_CHASSIS_ALIGN_RAD同约定,相对底盘;最短路径收敛)
#define FOLD_BIG_YAW_TOL_RAD        (0.05f) // rad,大yaw到位判定容差
#define FOLD_YAW_SMALL_LEFT_TOL_RAD (0.02f) // rad,小yaw顶左限位到位判定容差(约1.15°,编码器约26)
#define FOLD_YAW_SMALL_SPEED_RADPS  (2.0f)  // rad/s,折叠准备时小yaw推向左侧限位的参考角速度(斜坡)
#define FOLD_PITCH_DEG              (-3.0f) // 度,折叠准备与折叠/展开运动期间pitch参考(规范IMU Pitch,抬头为正)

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
    GIMBAL_BOOT_PITCH_HOLD, // 上电阶段仅Pitch水平闭环+重力前馈,两个Yaw保持零力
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

// 折叠状态机状态(fold.c维护,经fold_feed发布给cmd覆盖底盘/云台控制)
typedef enum
{
    FOLD_ST_IDLE = 0,      // 空闲/停机:不干预底盘与云台,fold电机零输入
    FOLD_ST_CHASSIS_ALIGN, // 折叠准备1:底盘跟随云台直到到位,fold电机保持在展开位
    FOLD_ST_YAW_PREP,      // 折叠准备2:小yaw顶左限位+大yaw到指定位置,fold电机保持在展开位
    FOLD_ST_FOLD_DOWN,     // 折叠中:fold电机斜坡向折叠位运动,云台保持锁定
    FOLD_ST_FOLDED,        // 折叠到位保持:云台保持锁定
    FOLD_ST_FOLD_UP,       // 展开中:fold电机斜坡向展开位运动(云台锁定状态沿用进入前)
    FOLD_ST_HOLD_UP,       // 展开到位保持:云台恢复正常控制
} fold_state_e;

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
    float yaw_small_speed_ff; // 小yaw角速度前馈(rad/s,闭环帧),自瞄接管时由视觉ref_yaw_v直通,替代参考数值微分

    uint8_t vision_aim; // 视觉自瞄接管标志:1=自瞄接管云台(大yaw归中死区切换为YAW_BIG_CENTER_DEADZONE_AIM),0=手动
    uint8_t fold_yaw_lock; // 折叠准备/保持标志:1=大yaw脱离偏角归中环,改为DM编码器角闭环到FOLD_BIG_YAW_POS_RAD(小yaw仍按yaw_small参考闭环)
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
    uint8_t chassis_aligned; // 底盘跟随到位标志:robot_cmd按|offset_angle|<FOLD_CHASSIS_ALIGN_TOL_DEG每周期判定,供fold状态机CHASSIS_ALIGN状态使用
} Fold_Ctrl_Cmd_s;

// fold发布的反馈数据,由cmd订阅:cmd据fold_state覆盖底盘/云台控制,折叠/展开过程中强制pitch参考为水平,并据两个目标角判切换方向
typedef struct
{
    float fold_angle;         // fold电机当前角度(运动中为斜坡轨迹中间值,停机时为position反馈)
    float fold_up_ref;        // 动态标定的展开位置参考(rad,上电首帧锚点+行程推得)
    float fold_down_ref;      // 动态标定的折叠位置参考(rad)
    uint8_t fold_in_progress; // 1=折叠/展开运动中,0=到位或停机
    uint8_t fold_state;       // fold_state_e 状态机当前状态,cmd据此覆盖底盘/云台控制
    uint8_t fold_yaw_lock;    // 1=折叠准备/折叠保持期间云台锁定(大yaw到宏位置+小yaw冻结/顶左限位),0=云台正常控制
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
    float yaw_big_pos_rad;     // 大yaw DM编码器position读数(rad),折叠准备时大yaw闭环与到位判定用
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H