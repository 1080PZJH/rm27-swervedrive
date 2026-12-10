#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 18u // UART路径(seasky协议)接收长度,保留
#define VISION_SEND_SIZE 36u

/* ============================================================================
 * Talos 自瞄上位机协议 (视觉组 talos-master, USB CDC Bulk 直连)
 * 帧格式: [sof 0x5A][len=payload字节数][id][payload...][eof 0xA5], 无CRC
 * 视觉->MCU: id=0x02 完整视觉指令包(USB模式) / id=0x04 仅target_yaw(串口模式)
 * MCU->视觉: id=0x01 全量IMU帧 / id=0x03 功能开关帧(低频)
 * 协议源: talos-master crates/hardware/at_gimbal/src/talos_gimbal/packet.hpp
 * ==========================================================================*/
#define TALOS_SOF 0x5A
#define TALOS_EOF 0xA5
#define TALOS_ID_VISION_CMD 0x02u // 视觉->MCU 完整指令帧
#define TALOS_ID_IMU 0x01u        // MCU->视觉 全量IMU帧
#define TALOS_ID_CAP 0x03u        // MCU->视觉 功能开关帧

#pragma pack(1)
/* 视觉->MCU id=0x02 完整视觉指令帧, 共33字节, 与视觉端SendVisionData逐字节对齐 */
typedef struct
{
    uint8_t sof;
    uint8_t len; /* =sizeof(data)=29 */
    uint8_t id;
    struct
    {
        uint8_t fire_advice; /* 开火建议:1=允许开火 */
        float target_yaw;    /* 目标偏航角(°), 与MCU上报的IMU yaw同帧 */
        float target_pitch;  /* 目标俯仰角(°), 视觉端已按其约定取负 */
        float ref_yaw_v;     /* yaw角速度前馈(°/s) */
        float ref_pitch_v;   /* pitch角速度前馈(°/s), 已取负 */
        float ref_yaw_a;     /* yaw角加速度前馈(°/s²) */
        float ref_pitch_a;   /* pitch角加速度前馈(°/s²), 已取负 */
        float distance;      /* 目标距离(m), <0表示无解 */
    } data;
    uint8_t eof;
} TalosVisionCmd_s;

/* MCU->视觉 id=0x01 全量IMU帧, 共37字节, 与视觉端ReceiveImuData逐字节对齐 */
typedef struct
{
    uint8_t sof;
    uint8_t len;
    uint8_t id;
    uint32_t time_stamp; /* ms */
    struct
    {
        uint8_t self_color;              /* 0=Red 1=Blue */
        float bullet_speed;              /* 弹速m/s(裁判系统) */
        float yaw, pitch, roll;          /* 云台姿态(rad, IMU原始帧) */
        float yaw_vel, pitch_vel, roll_vel; /* 角速度(rad/s) */
    } data;
    uint8_t eof;
} TalosImuData_s;

/* MCU->视觉 id=0x03 功能开关帧, 共11字节, 与视觉端ReceiveCapabilitiesData对齐 */
typedef struct
{
    uint8_t sof;
    uint8_t len;
    uint8_t id;
    uint32_t time_stamp; /* ms */
    struct
    {
        uint8_t following;  /* 1=云台跟随自瞄 */
        uint8_t power_rune; /* 1=打符模式 */
        uint8_t quanta;     /* 1=Quanta图传 */
    } data;
    uint8_t eof;
} TalosCapData_s;
#pragma pack()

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

/* 视觉接收数据, robot_cmd订阅使用
 * yaw/pitch已换算为云台闭环帧(rad), 可直接作为小yaw/pitch角度参考:
 *   yaw   = VISION_TARGET_DIR_YAW × GYRO2GIMBAL_DIR_YAW_SMALL × target_yaw × 0.0174533 (IMU YawTotalAngle帧)
 *   pitch = VISION_TARGET_DIR_PITCH × GYRO2GIMBAL_DIR_PITCH × (-target_pitch) × 0.0174533 (闭环ref=-IMU原始pitch)
 * 自瞄方向反了改robot_def.h的VISION_TARGET_DIR_*,不要翻GYRO2GIMBAL_DIR_*(影响反馈换算) */
typedef struct
{
    Fire_Mode_e fire_mode;      /* AUTO_FIRE=视觉建议开火 */
    Target_State_e target_state; /* NO_TARGET=离线或无解,否则TARGET_CONVERGING */
    Target_Type_e target_type;

    float yaw;   /* 目标yaw参考(rad,云台闭环帧) */
    float pitch; /* 目标pitch参考(rad,云台闭环帧) */
    float ref_yaw_v;   /* 目标yaw角速度(rad/s,闭环帧),robot_cmd按周期积分叠加到参考 */
    float ref_pitch_v; /* 目标pitch角速度(rad/s,闭环帧) */
    float distance;    /* 目标距离m,负值=无解 */
    uint8_t online;    /* 最近1s内收到有效视觉帧 */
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

/* 视觉发送数据(由VisionSetFlag/VisionSetAltitude填充,VisionSend打包发送) */
typedef struct
{
    Enemy_Color_e enemy_color;  /* 敌方颜色(0=蓝1=红,robot_def约定) */
    Work_Mode_e work_mode;      /* 工作模式:AIM映射following,BUFF映射power_rune */
    Bullet_Speed_e bullet_speed; /* 弹速档(裁判系统限速,当前无实测弹速,作为近似值下发) */

    float yaw;   /* IMU YawTotalAngle(rad) */
    float pitch; /* IMU Pitch(rad) */
    float roll;  /* IMU Roll(rad) */
    float yaw_vel;   /* yaw角速度(rad/s) */
    float pitch_vel; /* pitch角速度(rad/s) */
    float roll_vel;  /* roll角速度(rad/s) */
} Vision_Send_s;

/**
 * @brief 调用此函数初始化和视觉的USB通信(VISION_USE_VCP)
 *        或串口通信(VISION_USE_UART,seasky协议,保留旧路径)
 * @param handle 串口模式下的串口handle;USB模式下忽略
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);

/**
 * @brief 发送视觉数据:0x01全量IMU帧(每周期),0x03功能开关帧(降频)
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
 * @brief 设置发送数据的姿态部分(注意:入参为rad,IMU原始帧)
 *
 * @param yaw
 * @param pitch
 * @param roll
 */
void VisionSetAltitude(float yaw, float pitch, float roll);

/**
 * @brief 设置发送数据的角速度部分(rad/s,IMU Gyro)
 *
 */
void VisionSetVelocity(float yaw_vel, float pitch_vel, float roll_vel);

#endif // !MASTER_PROCESS_H
