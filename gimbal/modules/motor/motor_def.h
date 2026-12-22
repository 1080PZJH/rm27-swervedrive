/**
 * @file motor_def.h
 * @author neozng
 * @brief  电机通用的数据结构定义
 * @version beta
 * @date 2022-11-01
 *
 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */

#ifndef MOTOR_DEF_H
#define MOTOR_DEF_H

#include "controller.h"
#include "stdint.h"

#define LIMIT_MIN_MAX(x, min, max) (x) = (((x) <= (min)) ? (min) : (((x) >= (max)) ? (max) : (x)))

/**
 * @brief 闭环类型,按位定义,如果需要多个闭环,则使用按位或运算组合
 *        例如需要速度环和电流环: CURRENT_LOOP|SPEED_LOOP = 0b0011
 *        数值越小越靠内层(靠近电流),越大越靠外层(靠近角度)
 */
typedef enum
{
    OPEN_LOOP = 0b0000,              // 开环,参考值直接作为输出(常用于标定/调试)
    CURRENT_LOOP = 0b0001,           // 电流环(最内环),输出为电流(力矩)
    SPEED_LOOP = 0b0010,             // 速度环,输出作为电流环的参考
    ANGLE_LOOP = 0b0100,             // 角度环(最外环),输出作为速度环的参考

    // only for checking
    SPEED_AND_CURRENT_LOOP = 0b0011, // 速度环+电流环(串级)
    ANGLE_AND_SPEED_LOOP = 0b0110,   // 角度环+速度环(串级)
    ALL_THREE_LOOP = 0b0111,         // 角度环+速度环+电流环(三环串级)
} Closeloop_Type_e;

/**
 * @brief 前馈类型,按位定义,可使用按位或同时启用电流前馈和速度前馈
 */
typedef enum
{
    FEEDFORWARD_NONE = 0b00,                                                 // 不使用前馈
    CURRENT_FEEDFORWARD = 0b01,                                              // 电流前馈,叠加到电流环输出
    SPEED_FEEDFORWARD = 0b10,                                                // 速度前馈,叠加到速度环输出
    SPEED_REF_FEEDFORWARD = 0b100,                                           // 速度参考前馈,叠加到速度环参考(速度量纲,如自旋补偿),与SPEED_FEEDFORWARD(力矩量纲)独立
    CURRENT_AND_SPEED_FEEDFORWARD = CURRENT_FEEDFORWARD | SPEED_FEEDFORWARD, // 电流前馈+速度前馈
} Feedfoward_Type_e;

/* 反馈来源设定,若设为OTHER_FEED则需要指定数据来源指针,详见Motor_Controller_s*/
typedef enum
{
    MOTOR_FEED = 0, // 使用电机自身编码器/传感器反馈
    OTHER_FEED,     // 使用外部数据源反馈,需在Motor_Controller_s中指定指针
} Feedback_Source_e;

/* 电机正反转标志 */
typedef enum
{
    MOTOR_DIRECTION_NORMAL = 0,  // 正转,输出保持原方向
    MOTOR_DIRECTION_REVERSE = 1  // 反转,输出取反
} Motor_Reverse_Flag_e;

/* 反馈量正反标志 */
typedef enum
{
    FEEDBACK_DIRECTION_NORMAL = 0,  // 反馈方向正常
    FEEDBACK_DIRECTION_REVERSE = 1  // 反馈方向取反
} Feedback_Reverse_Flag_e;

/* 电机工作状态 */
typedef enum
{
    MOTOR_STOP = 0,    // 停止,输出置零/失能
    MOTOR_ENALBED = 1, // 使能,正常输出
} Motor_Working_Type_e;

/* 电机控制设置,包括闭环类型,反转标志和反馈来源 */
typedef struct
{
    Closeloop_Type_e outer_loop_type;              // 最外层的闭环,未设置时默认为最高级的闭环
    Closeloop_Type_e close_loop_type;              // 使用几个闭环(串级)
    Motor_Reverse_Flag_e motor_reverse_flag;       // 电机输出是否反转
    Feedback_Reverse_Flag_e feedback_reverse_flag; // 编码器反馈量是否取反
    Feedback_Source_e angle_feedback_source;       // 角度反馈来源(电机自身/外部)
    Feedback_Source_e speed_feedback_source;       // 速度反馈来源(电机自身/外部)
    Feedfoward_Type_e feedforward_flag;            // 前馈使能标志

} Motor_Control_Setting_s;

/* 电机控制器,包括其他来源的反馈数据指针,3环控制器和电机的参考输入*/
// 后续增加前馈数据指针
typedef struct
{
    float *other_angle_feedback_ptr; // 外部角度反馈数据指针(仅OTHER_FEED时使用)
    float *other_speed_feedback_ptr; // 外部速度反馈数据指针(仅OTHER_FEED时使用)
    float *speed_feedforward_ptr;    // 速度前馈数据指针
    float *current_feedforward_ptr;  // 电流前馈数据指针

    PIDInstance current_PID; // 电流环PID实例
    PIDInstance speed_PID;   // 速度环PID实例
    PIDInstance angle_PID;   // 角度环PID实例

    float pid_ref; // 参考输入,作为最外层闭环的输入,逐级通过串级闭环
} Motor_Controller_s;

/* 电机类型枚举 */
typedef enum
{
    MOTOR_TYPE_NONE = 0, // 未指定类型
    GM6020,              // 大疆 GM6020 云台电机
    M3508,               // 大疆 M3508 减速电机(配C620电调)
    M2006,               // 大疆 M2006 减速电机(配C610电调)
    LK9025,              // 瓴控 LK9025 电机
    HT04,                // 海泰 HT04 电机
    DM4310,              // 达妙 DM4310 电机
    DM4340,              // 达妙 DM4340 电机
} Motor_Type_e;

/**
 * @brief 电机控制器初始化结构体,包括三环PID的配置以及两个反馈数据来源指针
 *        如果不需要某个控制环,可以不设置对应的pid config
 *        需要其他数据来源进行反馈闭环,不仅要设置这里的指针还需要在Motor_Control_Setting_s启用其他数据来源标志
 */
typedef struct
{
    float *other_angle_feedback_ptr; // 角度反馈数据指针,注意电机使用total_angle
    float *other_speed_feedback_ptr; // 速度反馈数据指针,单位为angle per sec

    float *speed_feedforward_ptr;   // 速度前馈数据指针
    float *speed_ref_ff_ptr;        // 速度参考前馈数据指针(与速度反馈同量纲,叠加在速度环参考上)
    float *current_feedforward_ptr; // 电流前馈数据指针

    PID_Init_Config_s current_PID; // 电流环PID参数
    PID_Init_Config_s speed_PID;   // 速度环PID参数
    PID_Init_Config_s angle_PID;   // 角度环PID参数
} Motor_Controller_Init_s;

/* 用于初始化CAN电机的结构体,各类电机通用 */
typedef struct
{
    Motor_Controller_Init_s controller_param_init_config;    // 控制器参数(PID参数、反馈/前馈指针)
    Motor_Control_Setting_s controller_setting_init_config;  // 控制器设置(闭环类型、方向、反馈来源)
    Motor_Type_e motor_type;                                 // 电机类型
    CAN_Init_Config_s can_init_config;                       // CAN通信配置(句柄、收发ID、回调)
} Motor_Init_Config_s;

#endif // !MOTOR_DEF_H
