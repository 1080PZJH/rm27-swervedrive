#include "gimbal.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include <math.h>

// pitch重力前馈增益(N·m):前馈力矩=k*cos(IMU Pitch),k≈枪管水平时的重力保持力矩,EmberProbe在线标定
#define PITCH_GRAVITY_FF_K (1.6f)

// 小yaw解耦前馈增益(电压/N·m):大yaw期望力矩×k叠加到小yaw电压输出,抵消大yaw加速时对枪管的耦合拖拽,
// 符号含在k中(先0起调,抓τ与小yaw速度环输出的相关性定符号:补偿分量与τ同向k取正,反向取负),再从小到大整定幅值
#define YAW_SMALL_COUPLE_FF_K (1000.0f)//1000

// 小陀螺大yaw速度参考前馈:底盘自旋时大yaw须以-chassis_gz相对底盘转动才能保持枪口世界系指向,
// 该前馈把跟踪滞后从ω/Kp压到≈0,归中环Kp可保持适中(静态超调与自旋迟缓解耦);
// 理想增益幅值为1(rad/s→rad/s,1:1),符号按"DM编码器velocity正=物理逆时针"推导取-1,实车自旋时枪口反向加速则翻转符号
#define YAW_BIG_SPIN_FF_K (-1.6f)

// 自瞄专用PID初值(与手控分两套参数,由GimbalPIDApply按vision_aim逐周期切换);
// EmberProbe在线调好后回写此处,默认先与手控一致,不影响现有手感
#define YAW_SMALL_AIM_ANGLE_KP     (85.0f)
#define YAW_SMALL_AIM_ANGLE_KI     (0.0f)
#define YAW_SMALL_AIM_ANGLE_KD     (0.0f)
#define YAW_SMALL_AIM_ANGLE_MAXOUT (15.0f)
#define YAW_SMALL_AIM_SPEED_KP     (7500.0f)
#define YAW_SMALL_AIM_SPEED_KI     (0.0f)
#define YAW_SMALL_AIM_SPEED_KD     (0.0f)
#define PITCH_AIM_ANGLE_KP         (50.0f)
#define PITCH_AIM_ANGLE_KI         (10.0f)
#define PITCH_AIM_ANGLE_KD         (0.0f)
#define PITCH_AIM_ANGLE_MAXOUT     (3.0f)
#define PITCH_AIM_ANGLE_ILIM       (100.0f)
#define PITCH_AIM_SPEED_KP         (2.0f)
#define PITCH_AIM_SPEED_KI         (0.0f)
#define PITCH_AIM_SPEED_KD         (0.0f)
#define PITCH_AIM_SPEED_MAXOUT     (3.0f)
#define PITCH_AIM_SPEED_ILIM       (5.0f)

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *yaw_big_motor, *pitch_motor;
static DJIMotorInstance *yaw_small_motor;        // 小yaw(GM6020,FDCAN2 ID4),大小yaw协同的内环
static float yaw_small_angle_fb, yaw_small_gyro_fb;  // 小yaw专用IMU反馈缓冲:rad量纲,IMU已在INS输出端归一为规范右手系,直接取用
static float yaw_big_rel_angle_fb; // 大yaw角度环角度反馈:手控=小yaw编码器相对偏角(rad),自瞄锁位=大yaw自身DM连续角(1kHz刷新),折叠锁定=归一后的pos
static float yaw_big_pos_cont;     // 大yaw DM position连续展开角(rad):按±12.5/25rad回绕展开,模2π即真实物理角,避免回绕后raw值漂移7.6°/次
static float yaw_big_pos_last;     // 上拍大yaw DM原始position(rad),连续展开用
static float yaw_big_hold_pos;     // 自瞄锁位保持角(连续角rad):进入自瞄沿捕获,死区内冻结,偏角超死区才微调
static uint8_t yaw_big_hold_active; // 自瞄锁位标志:1=大yaw角度反馈切为自身DM编码器连续角,0=偏角归中环
static float yaw_small_ff;         // 大yaw力矩前馈到小yaw输出的电压指令,叠加在小yaw速度环之后
static float yaw_big_spin_ff;      // 小陀螺大yaw速度参考前馈(rad/s),= YAW_BIG_SPIN_FF_K * 底盘gz,经SPEED_REF_FEEDFORWARD通道叠加
static float yaw_small_speed_ff;       // 小yaw角速度前馈(rad/s,闭环帧),经SPEED_FEEDFORWARD通道叠加到速度环参考
static float yaw_small_ref_prev;       // 上一拍角度参考(控制帧rad),数值微分用
static float yaw_small_ref_dot_lpf;    // 低通后的参考角速度(rad/s)

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

static float pitch_gravity_ff; // pitch重力前馈力矩(N·m),= PITCH_GRAVITY_FF_K * cos(IMU Pitch)

// IMU反馈缓冲:INS输出端已按robot_def.h的IMU_SIGN_*统一为规范右手系(yaw逆时针+、pitch抬头+),
// 电机闭环只读这些缓冲,换IMU安装方向只改IMU_SIGN_*,不用动控制代码
static float yaw_big_gyro_fb, pitch_gyro_fb;   // 速度反馈(Gyro,rad/s)
static float yaw_big_angle_fb, pitch_angle_fb; // 角度反馈(YawTotalAngle/Pitch,rad)

volatile Dbg_s dbg = {
    .ys.lpfk = 0.3f,
    .ys.lim = 3.0f,
    .ys.glpfk = 0.3f,
};

static float yaw_small_gyro_lpf;                // 低通滤波器状态(rad/s)
static float yaw_small_gyro_raw;                // 原始角速度缓冲(rad/s),供dbg镜像对比

void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    Motor_Init_Config_s yaw_small_motor_config = {
        .can_init_config = {
            .can_handle = &hcan2, // FDCAN2
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 50,//50       // 角度环起步值(1/s),输出为速度参考(rad/s),在线整定
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 15, 
            },
            .speed_PID = {
                .Kp = 10000, //7500  
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5000,
                .MaxOut = 20000, // GM6020电压指令限幅
            },
            .other_angle_feedback_ptr = &yaw_small_angle_fb,
            .other_speed_feedback_ptr = &yaw_small_gyro_fb,
            .current_feedforward_ptr = &yaw_small_ff, // 大yaw力矩前馈通道
            .speed_feedforward_ptr = &yaw_small_speed_ff, // 角速度前馈通道(DJI框架下叠加到速度环参考,速度量纲)
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP, // 串级:角度环(IMU多圈角)→速度环(IMU角速度)→电压
            .feedforward_flag = CURRENT_FEEDFORWARD | SPEED_FEEDFORWARD, // 大yaw力矩前馈(电压)+小yaw角速度前馈(速度参考)
            // IMU已统一为规范右手系(yaw俯视逆时针为正),正指令=逆时针运动,故用NORMAL;
            // 若上电飞转说明方向反了,改REVERSE的同时需把robot_cmd手动/视觉yaw参考取反
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };

    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan3,
            .tx_id = 1,
            .rx_id = 0,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10.0f, // 角度环输出为速度参考(rad/s);原0.6按"度误差"整定,反馈改rad后×57.3等效(物理行为不变)
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 1,
                .MaxOut = 20, // 速度参考限幅(rad/s)
            },
            .speed_PID = {
                .Kp = 1.8f,//1.2ff
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5,
                .MaxOut = 7, // 力矩限幅(N·m),DM4310最大10
            },
            .other_angle_feedback_ptr = &yaw_big_rel_angle_fb, // 归中环:反馈=小yaw编码器相对偏角,参考固定0(GimbalTask内SetRef)
            .speed_ref_ff_ptr = &yaw_big_spin_ff, // 小陀螺底盘自旋角速度前馈通道(速度量纲,叠加到速度环参考)
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED, // 速度环用DM自身编码器,避免IMU把小yaw动作混进大yaw速度反馈
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP, // 串级:偏角环(小yaw编码器)→速度环(DM编码器)→力矩
            .feedforward_flag = SPEED_REF_FEEDFORWARD, // 启用速度参考前馈(小陀螺自旋补偿)
            // 速度反馈改为电机自身编码器后须用NORMAL:REVERSE会把输出取反,速度环变正反馈飞转
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = DM4310,
    };
    
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan3,
            .tx_id = 3,
            .rx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 50.0f, 
                .Ki = 10, 
                .Kd = 0, 
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 3, // 限制速度参考幅值(rad/s),与速度环能力匹配
            },
            .speed_PID = {
                .Kp = 2.0f,  
                .Ki = 0, 
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5,
                .MaxOut = 3,
            },
            .other_angle_feedback_ptr = &pitch_angle_fb,
            .other_speed_feedback_ptr = &pitch_gyro_fb,
            .speed_feedforward_ptr = &pitch_gravity_ff, // 重力前馈力矩,叠加在速度环输出之后
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,  // 角度反馈来自IMU的Pitch(other_angle_feedback_ptr),而非电机编码器
            .speed_feedback_source = OTHER_FEED,  // 速度反馈来自IMU的Gyro[0](other_speed_feedback_ptr),即机体x轴角速度
            .outer_loop_type = ANGLE_LOOP,        // 最外层为角度环(串级:角度环→速度环→力矩)
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP, // 角度环+速度环双环串级,由MCU端PID计算后输出力矩
            .feedforward_flag = SPEED_FEEDFORWARD, // 启用速度(力矩)前馈通道
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 实测正力矩使Gyro[0]反向,闭环正反馈,输出整体取反修正方向
        },
        .motor_type = DM4310,
    };

    yaw_small_motor = DJIMotorInit(&yaw_small_motor_config);
    yaw_big_motor = DMMotorInit(&yaw_config);
    pitch_motor = DMMotorInit(&pitch_config);

    // PID参数镜像读入初值,此后以镜像为准(GimbalTask每周期写回电机实例)
    dbg.p.pid.m.spd.kp = pitch_motor->speed_PID.Kp;
    dbg.p.pid.m.spd.ki = pitch_motor->speed_PID.Ki;
    dbg.p.pid.m.spd.kd = pitch_motor->speed_PID.Kd;
    dbg.p.pid.m.spd.mo = pitch_motor->speed_PID.MaxOut;
    dbg.p.pid.m.spd.il = pitch_motor->speed_PID.IntegralLimit;
    dbg.p.pid.m.ang.kp = pitch_motor->angle_PID.Kp;
    dbg.p.pid.m.ang.ki = pitch_motor->angle_PID.Ki;
    dbg.p.pid.m.ang.kd = pitch_motor->angle_PID.Kd;
    dbg.p.pid.m.ang.mo = pitch_motor->angle_PID.MaxOut;
    dbg.p.pid.m.ang.il = pitch_motor->angle_PID.IntegralLimit;
    dbg.p.ffk = PITCH_GRAVITY_FF_K; // 重力前馈增益初值(robot_def.h),上电后仍可用EmberProbe在线微调

    // yaw参数镜像读入初值(同pitch机制,此后以镜像为准)
    dbg.yb.pid.spd.kp = yaw_big_motor->speed_PID.Kp;
    dbg.yb.pid.spd.ki = yaw_big_motor->speed_PID.Ki;
    dbg.yb.pid.spd.kd = yaw_big_motor->speed_PID.Kd;
    dbg.yb.pid.ang.kp = yaw_big_motor->angle_PID.Kp;
    dbg.yb.pid.ang.ki = yaw_big_motor->angle_PID.Ki;
    dbg.yb.pid.ang.kd = yaw_big_motor->angle_PID.Kd;
    dbg.yb.pid.ang.mo = yaw_big_motor->angle_PID.MaxOut;
    dbg.yb.ffk = YAW_SMALL_COUPLE_FF_K; // 符号与幅值均含在宏中,0起调,上电后仍可EmberProbe在线微调

    // 小yaw参数镜像读入初值(同yaw机制,DJI电机PID嵌套在motor_controller下)
    dbg.ys.pid.m.spd.kp = yaw_small_motor->motor_controller.speed_PID.Kp;
    dbg.ys.pid.m.spd.ki = yaw_small_motor->motor_controller.speed_PID.Ki;
    dbg.ys.pid.m.spd.kd = yaw_small_motor->motor_controller.speed_PID.Kd;
    dbg.ys.pid.m.ang.kp = yaw_small_motor->motor_controller.angle_PID.Kp;
    dbg.ys.pid.m.ang.ki = yaw_small_motor->motor_controller.angle_PID.Ki;
    dbg.ys.pid.m.ang.kd = yaw_small_motor->motor_controller.angle_PID.Kd;
    dbg.ys.pid.m.ang.mo = yaw_small_motor->motor_controller.angle_PID.MaxOut;
    dbg.ys.ffk = 2.0f; // 角速度前馈(规范帧rad/s→rad/s),0起调,确认方向与幅值后在线上调

    // 自瞄专用PID参数镜像初值(默认与手控一致,后续由EmberProbe在线整定)
    dbg.p.pid.a.spd.kp = PITCH_AIM_SPEED_KP;
    dbg.p.pid.a.spd.ki = PITCH_AIM_SPEED_KI;
    dbg.p.pid.a.spd.kd = PITCH_AIM_SPEED_KD;
    dbg.p.pid.a.spd.mo = PITCH_AIM_SPEED_MAXOUT;
    dbg.p.pid.a.spd.il = PITCH_AIM_SPEED_ILIM;
    dbg.p.pid.a.ang.kp = PITCH_AIM_ANGLE_KP;
    dbg.p.pid.a.ang.ki = PITCH_AIM_ANGLE_KI;
    dbg.p.pid.a.ang.kd = PITCH_AIM_ANGLE_KD;
    dbg.p.pid.a.ang.mo = PITCH_AIM_ANGLE_MAXOUT;
    dbg.p.pid.a.ang.il = PITCH_AIM_ANGLE_ILIM;
    dbg.ys.pid.a.spd.kp = YAW_SMALL_AIM_SPEED_KP;
    dbg.ys.pid.a.spd.ki = YAW_SMALL_AIM_SPEED_KI;
    dbg.ys.pid.a.spd.kd = YAW_SMALL_AIM_SPEED_KD;
    dbg.ys.pid.a.ang.kp = YAW_SMALL_AIM_ANGLE_KP;
    dbg.ys.pid.a.ang.ki = YAW_SMALL_AIM_ANGLE_KI;
    dbg.ys.pid.a.ang.kd = YAW_SMALL_AIM_ANGLE_KD;
    dbg.ys.pid.a.ang.mo = YAW_SMALL_AIM_ANGLE_MAXOUT;

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    DMMotorEnable(pitch_motor);
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    // 小陀螺大yaw速度参考前馈:cmd仅在CHASSIS_ROTATE模式填chassis_gz(其余模式为0,前馈自动失效),
    // 经SPEED_REF_FEEDFORWARD通道叠加到速度环参考,与DM编码器速度反馈同帧
    yaw_big_spin_ff = YAW_BIG_SPIN_FF_K * gimbal_cmd_recv.chassis_gz;

    // 大yaw连续展开角已在GimbalFeedbackUpdate()中1kHz刷新(见该函数),本拍归中/折叠锁定/反馈直接使用

    // 大yaw归中环/自瞄锁位参考(须在模式分发前算好:大yaw参考由本拍偏角决定)
    float yaw_big_center_ref = YawBigCenterRefUpdate();

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
        // 停止
        case GIMBAL_ZERO_FORCE:
            DMMotorStop(yaw_big_motor);
            DMMotorStop(pitch_motor);
            DJIMotorStop(yaw_small_motor);
            break;
        // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
        case GIMBAL_GYRO_MODE: // 后续只保留此模式
            DMMotorEnable(yaw_big_motor);
            DMMotorEnable(pitch_motor);
            DJIMotorEnable(yaw_small_motor);
            DMMotorSetRef(yaw_big_motor, yaw_big_center_ref); // 大yaw归中环参考(偏角死区钳位,见上方计算)
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // pitch角度参考(rad),robot_cmd中做角度增量和软件限位
            DJIMotorSetRef(yaw_small_motor, gimbal_cmd_recv.yaw_small); // 小yaw角度参考(rad),robot_cmd中摇杆角度增量,松手保持当前指向
            break;
        // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
        case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
            DMMotorEnable(yaw_big_motor);
            DMMotorEnable(pitch_motor);
            DJIMotorEnable(yaw_small_motor);
            DMMotorSetRef(yaw_big_motor, yaw_big_center_ref); // 大yaw归中环参考(偏角死区钳位)
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // pitch角度参考(rad),robot_cmd中做角度增量和软件限位
            DJIMotorSetRef(yaw_small_motor, gimbal_cmd_recv.yaw_small); // 小yaw角度参考(rad),robot_cmd中摇杆角度增量,松手保持当前指向
            break;
        // 上电阶段:仅Pitch做IMU水平角度闭环+重力前馈(见GimbalFeedforwardUpdate),两个Yaw零力
        case GIMBAL_BOOT_PITCH_HOLD:
            DMMotorStop(yaw_big_motor);
            DJIMotorStop(yaw_small_motor);
            DMMotorEnable(pitch_motor);
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // 上电参考0°(水平),robot_cmd中固定
            break;
        default:
            break;  
    }


    // 小yaw角速度前馈
    YawSmallSpeedFFUpdate();

    // 设置反馈数据(IMU姿态+大yaw单圈角)
    GimbalFeedbackDataUpdate();

    // 更新调试镜像变量
    dbg.p.ref = pitch_motor->pid_ref / 0.0174532925f; // 换算帧rad→规范IMU角度制(°),与dbg.p.ang同帧同量纲(抬头为正),便于波形对比
    dbg.p.gyro = pitch_gyro_fb;
    dbg.p.out = pitch_motor->speed_PID.Output;
    dbg.p.tq = pitch_motor->measure.torque;
    dbg.p.err = pitch_motor->speed_PID.Err * 57.29578f; // 速度环误差rad/s→°/s
    dbg.p.it = pitch_motor->speed_PID.ITerm;
    dbg.p.ang = gimba_IMU_data->Pitch;
    dbg.p.stop = pitch_motor->stop_flag;
    dbg.p.aerr = pitch_motor->angle_PID.Err * 57.29578f; // 角度环误差rad→度,与dbg.p.ref/ang同量纲,便于叠加对比
    dbg.p.aout = pitch_motor->angle_PID.Output;

    // yaw调试镜像更新
    dbg.yb.ref = yaw_big_motor->pid_ref; // 角度环参考(=偏角死区钳位后的归中目标偏角)
    dbg.yb.gyro = yaw_big_gyro_fb;
    dbg.yb.fdb = yaw_big_motor->measure.velocity; // DM编码器转速,速度环真实反馈(MOTOR_FEED)
    dbg.yb.out = yaw_big_motor->speed_PID.Output;
    dbg.yb.ang = yaw_big_angle_fb;
    dbg.yb.pos = yaw_big_pos_cont; // 大yaw连续展开角(rad,模2π=物理角),折叠目标核对用
    dbg.yb.rel = gimbal_feedback_data.yaw_small_rel_angle; // 小yaw相对偏角(折叠锁定期间反馈被大yaw位置占用,此处取真实偏角)
    dbg.yb.gz = gimbal_cmd_recv.chassis_gz; // 底盘回传自旋角速度(仅CHASSIS_ROTATE模式非零,符号核对用)
    dbg.yb.sff = yaw_big_spin_ff; // 自旋前馈实际叠加到速度环参考的值,应=K*dbg.yb.gz
    dbg.ys.ecd = (float)yaw_small_motor->measure.ecd;
    dbg.yb.aout = yaw_big_motor->angle_PID.Output; // 角度环输出=速度环的速度参考
    dbg.yb.cur = yaw_big_motor->measure.torque; // 力矩(N·m),不是电流
    dbg.yb.stop = yaw_big_motor->stop_flag;

    // 小yaw调试镜像已移至GimbalFeedforwardUpdate()以1kHz刷新(此处200Hz刷新会折叠>100Hz频率分量,频率分析失真)

    // yaw参数写回(同pitch机制)
    yaw_big_motor->speed_PID.Kp = dbg.yb.pid.spd.kp;
    yaw_big_motor->speed_PID.Ki = dbg.yb.pid.spd.ki;
    yaw_big_motor->speed_PID.Kd = dbg.yb.pid.spd.kd;
    yaw_big_motor->angle_PID.Kp = dbg.yb.pid.ang.kp;
    yaw_big_motor->angle_PID.Ki = dbg.yb.pid.ang.ki;
    yaw_big_motor->angle_PID.Kd = dbg.yb.pid.ang.kd;
    yaw_big_motor->angle_PID.MaxOut = dbg.yb.pid.ang.mo;

    // pitch重力前馈与小yaw解耦前馈均已移至GimbalFeedforwardUpdate(),以1kHz刷新(见该函数注释)

    // 小yaw/pitch PID参数写回(手控/自瞄两套按vision_aim逐周期选择)
    GimbalPIDApply();

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}

/* 云台IMU反馈缓冲1kHz刷新(原先在200Hz的GimbalTask中更新,反馈阶梯化、延迟最大5ms):
 * 带方向系数换算后写入统一反馈缓冲,电机闭环(other_angle/speed_feedback_ptr)与dbg镜像均读缓冲;
 * 须在MotorControlTask()之前调用,保证本拍闭环用的是最新解算结果 */
void GimbalFeedbackUpdate()
{
    // IMU已在INS输出端按IMU_SIGN_*归一为规范右手系(俯视逆时针+、抬头+),此处直接取用
    yaw_big_gyro_fb = gimba_IMU_data->Gyro[2];
    pitch_gyro_fb   = gimba_IMU_data->Gyro[0];
    // 注意:QEKF的YawTotalAngle/Pitch为度(内部已乘57.2958),而Gyro为rad/s、ref为rad,角度反馈必须×0.0174533对齐量纲
    yaw_big_angle_fb   = gimba_IMU_data->YawTotalAngle * 0.0174532925f; // 度→rad
    pitch_angle_fb = gimba_IMU_data->Pitch * 0.0174532925f;       // 度→rad
    yaw_small_angle_fb = gimba_IMU_data->YawTotalAngle * 0.0174532925f; // 度→rad,与ref同量纲
    float yaw_gyro_raw = gimba_IMU_data->Gyro[2]; // 已是rad/s
    yaw_small_gyro_raw = yaw_gyro_raw;
    // 一阶低通滤除陀螺仪高频噪声(y += k*(x-y)):只滤速度环反馈,角度反馈走QEKF解算本身平滑,不在此处理;
    // 注意滤波引入相位滞后,若振荡源于闭环失稳而非噪声,加重滤波会进一步降低相位裕量
    yaw_small_gyro_lpf += dbg.ys.glpfk * (yaw_gyro_raw - yaw_small_gyro_lpf);
    yaw_small_gyro_fb = yaw_small_gyro_lpf;

    // 大yaw连续展开角1kHz刷新(原在200Hz GimbalTask):自瞄锁位/折叠位置环的角度反馈与参考同帧,反馈延迟从最大5ms降到1ms
    YawBigPosContUpdate();
    // 自瞄锁位:角度反馈切为大yaw自身DM编码器连续角,与GimbalTask下发的保持角参考配合形成位置刚度抗小yaw扰动
    if (yaw_big_hold_active)
        yaw_big_rel_angle_fb = yaw_big_pos_cont;
}

/* 云台前馈统一1kHz刷新(原先在200Hz的GimbalTask中计算,刷新慢导致前馈阶梯化、延迟最大5ms):
 * 1. pitch重力前馈:K*cos(IMU Pitch),力矩量纲,由DMMotorControl叠加在速度环输出之后
 * 2. 大yaw→小yaw解耦前馈:大yaw输出力矩按系数反向叠加到小yaw电压输出,抵消大yaw转动对枪管的拖拽,
 *    依赖本拍DMMotorControl算出的yaw_big速度环输出,故须在MotorControlTask之后调用;
 *    两者均在下一拍电机控制中读取使用,陈旧度1ms封顶 */
void GimbalFeedforwardUpdate()
{
    pitch_gravity_ff = dbg.p.ffk * cosf(gimba_IMU_data->Pitch * 0.0174532925f); // Pitch为度,转弧度后取cos
    dbg.p.ff = pitch_gravity_ff; // 镜像供EmberProbe观察实际前馈力矩
    yaw_small_ff = dbg.yb.ffk * yaw_big_motor->speed_PID.Output; // 大yaw期望力矩→小yaw电压,符号含在k中
    dbg.yb.ff = yaw_small_ff;

    // 小yaw调试镜像1kHz刷新(原在200Hz GimbalTask,镜像采样率低于真实振荡频率会折叠:
    // 200Hz镜像把>100Hz分量折到<100Hz,如153Hz折叠成47Hz,频率分析须用本组1kHz镜像配合EmberProbe≥300Hz轮询)
    dbg.ys.ref = yaw_small_motor->motor_controller.pid_ref * 57.29578f;   // 角度制便于EmberProbe叠加波形(与dbg.ys.ang同为规范帧逆时针+)
    dbg.ys.ang = yaw_small_angle_fb * 57.29578f;
    dbg.ys.aerr = yaw_small_motor->motor_controller.angle_PID.Err * 57.29578f; // 角度环误差(rad→度)
    dbg.ys.gyro = yaw_small_gyro_fb;
    dbg.ys.graw = yaw_small_gyro_raw;
    dbg.ys.aout = yaw_small_motor->motor_controller.angle_PID.Output;
    dbg.ys.out = yaw_small_motor->motor_controller.speed_PID.Output;
    dbg.ys.it = yaw_small_motor->motor_controller.speed_PID.Iout;
    dbg.ys.ff = yaw_small_speed_ff; // 实际叠加的角速度前馈,应=K*滤波后参考角速度
}

/* 大yaw归中参考计算:小yaw编码器相对大yaw的偏角折算成rad并按±180°展开(0=机械中位)
 * 手控:按偏角死区钳位得到归中角度参考,角度反馈=偏角(rel),死区内ref=rel误差恒0仅速度环阻尼;
 * 自瞄锁位:角度反馈切为大yaw自身DM编码器连续角(1kHz刷新,见GimbalFeedbackUpdate),参考=保持角H(进入沿捕获后冻结),
 *          仅当|偏角|超过死区才微调H把偏角拉回死区边界;死区内位置环提供刚度,抗小yaw静摩擦/反作用扰动,
 *          不再像"死区内ref=rel"那样误差恒0、只剩速度环阻尼而被小yaw带动
 * 副作用:更新yaw_big_rel_angle_fb(角度环反馈)、gimbal_feedback_data.yaw_small_rel_angle(回传cmd)、dbg.yb.cref镜像
 * 返回值:大yaw角度环参考(rad) */
float YawBigCenterRefUpdate(void)
{
    int32_t yaw_small_rel_ecd = (int32_t)yaw_small_motor->measure.ecd - YAW_SMALL_CENTER_ECD;
    if (yaw_small_rel_ecd > 4096)
        yaw_small_rel_ecd -= 8192;
    else if (yaw_small_rel_ecd < -4096)
        yaw_small_rel_ecd += 8192;
    float yaw_big_rel_rad = YAW_BIG_REL2GIMBAL_DIR * (float)yaw_small_rel_ecd * ECD_ANGLE_COEF_DJI * 0.0174532925f;
    gimbal_feedback_data.yaw_small_rel_angle = yaw_big_rel_rad; // 与归中环反馈同值:符号恒为"枪管沿DM正方向偏为负"(与大yaw单圈角约定相反),robot_cmd叠加进offset_angle时取反

    // 折叠准备/保持:大yaw脱离偏角归中环,改用DM编码器绝对角闭环到宏指定位置;
    // 反馈按目标所在圈归一(±π)保证走最短路径;偏角仍照常回传供cmd计算offset_angle
    if (gimbal_cmd_recv.fold_yaw_lock)
    {
        yaw_big_hold_active = 0; // 折叠锁定优先,退出自瞄锁位
        // 使用连续展开角而非raw position:raw在±12.5rad回绕时因回绕周期25rad≠8π会产生7.6°/次的物理角漂移,
        // 小陀螺累计多圈后raw值模2π与目标相同但物理姿态已偏,导致提前折叠/折叠位姿错误
        float pos = yaw_big_pos_cont;
        while (pos - FOLD_BIG_YAW_POS_RAD > 3.14159265f)
            pos -= 6.2831853f;
        while (pos - FOLD_BIG_YAW_POS_RAD < -3.14159265f)
            pos += 6.2831853f;
        yaw_big_rel_angle_fb = pos;
        dbg.yb.cref = FOLD_BIG_YAW_POS_RAD;
        return FOLD_BIG_YAW_POS_RAD;
    }

    // 自瞄锁位:进入沿捕获当前大yaw连续角作为保持角H,角度反馈切为自身DM编码器连续角;
    // 偏角超死区才移动H把偏角拉回死区边界,死区内H冻结、位置环只抗扰动不跟随小yaw
    if (gimbal_cmd_recv.vision_aim)
    {
        if (!yaw_big_hold_active)
        {
            yaw_big_hold_pos = yaw_big_pos_cont;
            yaw_big_rel_angle_fb = yaw_big_pos_cont; // 反馈先切pos再置标志,避免1kHz任务抢占时参考仍是手控偏角(≈0)而反馈已是pos(≈3.28)产生误差冲击
            DMMotorSetRef(yaw_big_motor, yaw_big_hold_pos); // 参考与反馈同拍切到保持角,GimbalTask随后SetRef同值
            yaw_big_hold_active = 1;
        }
        float deadzone_rad = YAW_BIG_CENTER_DEADZONE_AIM * 0.0174532925f; // 宏为角度制(度),闭环量为rad
        if (yaw_big_rel_rad > deadzone_rad)
            yaw_big_hold_pos -= (yaw_big_rel_rad - deadzone_rad); // 偏角过大→降低保持角,把偏角拉回死区边界
        else if (yaw_big_rel_rad < -deadzone_rad)
            yaw_big_hold_pos += (-deadzone_rad - yaw_big_rel_rad);
        yaw_big_rel_angle_fb = yaw_big_pos_cont; // 本拍同步为pos,避免切换拍反馈仍为rel(≈0)与参考pos(≈3.28)差出巨大误差冲击
        dbg.yb.cref = yaw_big_hold_pos;
        return yaw_big_hold_pos;
    }
    yaw_big_hold_active = 0;

    // 手控归中:反馈=偏角,参考=偏角死区钳位:死区内ref=当前偏角(角度环误差恒0,大yaw只由速度环阻尼保持,跟随小yaw不出归中力矩);
    // 超死区ref=死区边界(拉回边界即停,避免在死区边缘往复抖动),即小yaw偏角超过死区后大yaw才归中
    yaw_big_rel_angle_fb = yaw_big_rel_rad;
    float yaw_big_center_ref;
    float deadzone_rad = YAW_BIG_CENTER_DEADZONE * 0.0174532925f; // 宏为角度制(度),闭环量为rad
    if (yaw_big_rel_rad > deadzone_rad)
        yaw_big_center_ref = deadzone_rad;
    else if (yaw_big_rel_rad < -deadzone_rad)
        yaw_big_center_ref = -deadzone_rad;
    else
        yaw_big_center_ref = yaw_big_rel_rad;
    dbg.yb.cref = yaw_big_center_ref; // 归中参考镜像(偏角死区钳位)
    return yaw_big_center_ref;
}

/* 小yaw角速度前馈,经SPEED_FEEDFORWARD通道叠加到速度环参考:
 * 自瞄接管时直通视觉目标角速度ref_yaw_v(干净、无微分噪声与一拍延迟);
 * 手动模式用参考数值微分+限幅(防换目标阶跃)+低通(抑制量化噪声) */
void YawSmallSpeedFFUpdate(void)
{
    if (gimbal_cmd_recv.vision_aim)
    {
        yaw_small_ref_dot_lpf = 0.0f; // 清微分低通状态,切回手动时无残留尖峰
        yaw_small_speed_ff = dbg.ys.ffk * gimbal_cmd_recv.yaw_small_speed_ff;
    }
    else
    {
        float yaw_small_ref_dot_raw = (yaw_small_motor->motor_controller.pid_ref - yaw_small_ref_prev) / 0.005f; // RobotTask 200Hz
        if (yaw_small_ref_dot_raw > dbg.ys.lim)  // 参考阶跃(换目标/模式切换)限幅,防前馈尖峰(系数在线可调)
            yaw_small_ref_dot_raw = dbg.ys.lim;
        else if (yaw_small_ref_dot_raw < -dbg.ys.lim)
            yaw_small_ref_dot_raw = -dbg.ys.lim;
        yaw_small_ref_dot_lpf += dbg.ys.lpfk * (yaw_small_ref_dot_raw - yaw_small_ref_dot_lpf); // 一阶低通(200Hz,系数在线可调,0.3截止约13.6Hz):抑制参考高频抖动进前馈,保留目标机动带宽
        yaw_small_speed_ff = dbg.ys.ffk * yaw_small_ref_dot_lpf;
    }
    yaw_small_ref_prev = yaw_small_motor->motor_controller.pid_ref;
}

/* 大yaw DM position连续展开角更新(200Hz调用一次):
 * DM position范围±12.5rad,到达边界回绕跳变25rad;按25rad展开成连续角后模2π即真实物理角。
 * 注意raw position本身回绕后模2π会漂移(25rad≠4整圈,每次回绕差0.1327rad≈7.6°),
 * 小陀螺连续同向旋转累计多圈后raw值不可再直接用于折叠目标比较/角度闭环 */
float YawBigPosContUpdate(void)
{
    float pos = yaw_big_motor->measure.position;
    float delta = pos - yaw_big_pos_last;
    if (delta > DM_P_MAX) // 单周期正常增量远小于半窗口,超过即视为回绕
        delta -= (DM_P_MAX - DM_P_MIN);
    else if (delta < DM_P_MIN)
        delta += (DM_P_MAX - DM_P_MIN);
    yaw_big_pos_cont += delta;
    yaw_big_pos_last = pos;
    return yaw_big_pos_cont;
}

/* 设置回传反馈数据,主要是imu和yaw的ecd */
void GimbalFeedbackDataUpdate(void)
{
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    // 用连续展开角折算0~360°供底盘跟随,避免回绕跳变
    float yaw_deg = fmodf(yaw_big_pos_cont * 57.29578f, 360.0f);
    if (yaw_deg < 0)
        yaw_deg += 360.0f;
    gimbal_feedback_data.yaw_motor_single_round_angle = (uint16_t)yaw_deg;
    gimbal_feedback_data.yaw_big_pos_rad = yaw_big_pos_cont; // 折叠准备时大yaw闭环/到位判定用(连续角)
}

/* 小yaw/pitch PID参数写回:手控用dbg.*.pid.m一套,自瞄(vision_aim=1)用dbg.*.pid.a一套,
 * 逐周期按标志选择(无需状态机,切换5ms内生效,两套均可EmberProbe在线整定);
 * 模式切换沿清积分项,避免旧模式积分残留导致切换瞬间输出冲击 */
void GimbalPIDApply(void)
{
    static uint8_t last_vision_aim = 0;
    if (gimbal_cmd_recv.vision_aim != last_vision_aim)
    {
        pitch_motor->angle_PID.Iout = 0;
        pitch_motor->angle_PID.ITerm = 0;
        pitch_motor->speed_PID.Iout = 0;
        pitch_motor->speed_PID.ITerm = 0;
        yaw_small_motor->motor_controller.angle_PID.Iout = 0;
        yaw_small_motor->motor_controller.angle_PID.ITerm = 0;
        yaw_small_motor->motor_controller.speed_PID.Iout = 0;
        yaw_small_motor->motor_controller.speed_PID.ITerm = 0;
        last_vision_aim = gimbal_cmd_recv.vision_aim;
    }

    if (gimbal_cmd_recv.vision_aim)
    {
        // 自瞄一套
        yaw_small_motor->motor_controller.speed_PID.Kp = dbg.ys.pid.a.spd.kp;
        yaw_small_motor->motor_controller.speed_PID.Ki = dbg.ys.pid.a.spd.ki;
        yaw_small_motor->motor_controller.speed_PID.Kd = dbg.ys.pid.a.spd.kd;
        yaw_small_motor->motor_controller.angle_PID.Kp = dbg.ys.pid.a.ang.kp;
        yaw_small_motor->motor_controller.angle_PID.Ki = dbg.ys.pid.a.ang.ki;
        yaw_small_motor->motor_controller.angle_PID.Kd = dbg.ys.pid.a.ang.kd;
        yaw_small_motor->motor_controller.angle_PID.MaxOut = dbg.ys.pid.a.ang.mo;

        pitch_motor->speed_PID.Kp = dbg.p.pid.a.spd.kp;
        pitch_motor->speed_PID.Ki = dbg.p.pid.a.spd.ki;
        pitch_motor->speed_PID.Kd = dbg.p.pid.a.spd.kd;
        pitch_motor->speed_PID.MaxOut = dbg.p.pid.a.spd.mo;
        pitch_motor->speed_PID.IntegralLimit = dbg.p.pid.a.spd.il;
        pitch_motor->angle_PID.Kp = dbg.p.pid.a.ang.kp;
        pitch_motor->angle_PID.Ki = dbg.p.pid.a.ang.ki;
        pitch_motor->angle_PID.Kd = dbg.p.pid.a.ang.kd;
        pitch_motor->angle_PID.MaxOut = dbg.p.pid.a.ang.mo;
        pitch_motor->angle_PID.IntegralLimit = dbg.p.pid.a.ang.il;
    }
    else
    {
        // 手控一套
        yaw_small_motor->motor_controller.speed_PID.Kp = dbg.ys.pid.m.spd.kp;
        yaw_small_motor->motor_controller.speed_PID.Ki = dbg.ys.pid.m.spd.ki;
        yaw_small_motor->motor_controller.speed_PID.Kd = dbg.ys.pid.m.spd.kd;
        yaw_small_motor->motor_controller.angle_PID.Kp = dbg.ys.pid.m.ang.kp;
        yaw_small_motor->motor_controller.angle_PID.Ki = dbg.ys.pid.m.ang.ki;
        yaw_small_motor->motor_controller.angle_PID.Kd = dbg.ys.pid.m.ang.kd;
        yaw_small_motor->motor_controller.angle_PID.MaxOut = dbg.ys.pid.m.ang.mo;

        pitch_motor->speed_PID.Kp = dbg.p.pid.m.spd.kp;
        pitch_motor->speed_PID.Ki = dbg.p.pid.m.spd.ki;
        pitch_motor->speed_PID.Kd = dbg.p.pid.m.spd.kd;
        pitch_motor->speed_PID.MaxOut = dbg.p.pid.m.spd.mo;
        pitch_motor->speed_PID.IntegralLimit = dbg.p.pid.m.spd.il;
        pitch_motor->angle_PID.Kp = dbg.p.pid.m.ang.kp;
        pitch_motor->angle_PID.Ki = dbg.p.pid.m.ang.ki;
        pitch_motor->angle_PID.Kd = dbg.p.pid.m.ang.kd;
        pitch_motor->angle_PID.MaxOut = dbg.p.pid.m.ang.mo;
        pitch_motor->angle_PID.IntegralLimit = dbg.p.pid.m.ang.il;
    }
}
