/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "ma600_task.h"
#include "referee_UI.h"
#include "arm_math.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 步骤0:单位统一,轮线速度(m/s)→电机转子角速度
 * 注意:本框架DJI速度反馈speed_aps单位是deg/s(RPM_2_ANGLE_PER_SEC=360/60),故此处输出deg/s与其同量纲;
 * 此前漏乘RAD_2_DEGREE,ref比反馈小57.3倍,满杆轮速只有设计值1/57(表现为"驱动轮不转/极慢")
 */
#define WHEEL_RADIUS_M (RADIUS_WHEEL / 1000.0f)
#define WHEEL_V2ROTOR_W(v) ((v) / WHEEL_RADIUS_M * REDUCTION_RATIO_WHEEL * RAD_2_DEGREE)

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID
static PIDInstance chassis_follow_PID;     // 跟随云台PID:偏角(rad)→wz(rad/s),参数初值见robot_def.h,在线镜像dbg_c.flw.pid
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back
static DJIMotorInstance *steer_motor_lf, *steer_motor_rf, *steer_motor_lb, *steer_motor_rb; // left right forward back

/* ---------------------- 舵向上电回正 ---------------------- */
#define STEER_CENTER_TIMEOUT_MS 3000u // 诊断用临时放宽到30s,便于EmberProbe观察回正过程
#define STEER_CENTER_EPS 1.0f        // 回正到位阈值(deg,约1°)
// 数组下标统一为 [lf, rf, lb, rb]
static DJIMotorInstance *steer_motor[4];
// MA600实例号(CS1~CS4对应idx 0~3),下标[lf,rf,lb,rb]
// 实际接线: lf=idx3@CS4, rf=idx0@CS1, lb=idx2@CS3, rb=idx1@CS2
static const uint8_t steer_ma600_idx[4] = {3, 0, 2, 1};
// 回正目标角(deg,0~360): 把轮子摆正后,将MA600GetAngleDeg(idx)的读数填到这里
static float steer_center_deg[4] = {59.6f, 24.1f, 8.2f, 131.1f};
static float steer_angle_cont[4];     // 连续化(消除0/360回绕)的舵向角(deg),作为DJI角度环OTHER_FEED
static float steer_angle_prev[4];     // 上一拍单圈角(deg),用于unwrap
static uint8_t steer_unwrap_started;  // 首拍同步标志
static uint8_t chassis_centering = 0; // 上电归位开关:舵轮运动学启用后不再必须归位(任意初始角度都会走最短路径),置1可重新启用,架调期推荐开着当接线自检

/* ---------------- 调参用调试镜像结构体(定义见chassis.h) ----------------
 * 下标统一为 [0=lf, 1=rf, 2=lb, 3=rb],每周期由DebugUpdate()从电机实例同步
 * st.dir为角度环输出方向极性:正电流使MA600角度增大填1,减小填-1(接线属性,可在线修改)
 */
volatile ChassisDbg_s dbg_c = {
    .st.dir = {1.f, 1.f, 1.f, 1.f},
};

/* ================= 舵轮运动学(移植自Rudder-Swerve-Control,步骤1/2) ================= */
#define STEER_KIN_DIR 1.0f        // MA600连续角增大的方向与底盘逆时针(wz正向)一致填1,相反填-1,架空验证!
#define STEER_LOW_SPEED_EPS 0.05f // 合成速度低于此值(m/s)保持舵角不动,防atan2在零速处抖动
#define STEER_DEADZONE_DEG 3.0f   // 舵角误差小于此值时不再压轮速(cos³置1),防四轮转速微小不一致

/* 舵轮模块中心坐标:右手系x前y左(wz逆时针为正),单位m,下标[0=lf,1=rf,2=lb,3=rb] */
#define HALF_WHEEL_BASE_M (HALF_WHEEL_BASE / 1000.0f)
#define HALF_TRACK_WIDTH_M (HALF_TRACK_WIDTH / 1000.0f)
static const float wheel_pos_x[4] = {HALF_WHEEL_BASE_M, HALF_WHEEL_BASE_M, -HALF_WHEEL_BASE_M, -HALF_WHEEL_BASE_M};
static const float wheel_pos_y[4] = {HALF_TRACK_WIDTH_M, -HALF_TRACK_WIDTH_M, HALF_TRACK_WIDTH_M, -HALF_TRACK_WIDTH_M};

/* 驱动轮电机安装方向:输出正转使轮子向前滚填1,向后填-1;初值沿用旧全向解算的vx正负号,架空逐轮验证后修正 */
static const float wheel_dir_sign[4] = {-1.f, 1.f, -1.f, 1.f};

static float swerve_angle[4];      // 各舵相对正前方的目标角(deg,逆时针为正),速度趋零时保持不变
static float steer_target_cont[4]; // 舵向目标(MA600连续角坐标,deg),供EmberProbe观察
static float steer_dir[4] = {1.f, 1.f, 1.f, 1.f};  // 最优角翻转标志:1正常,-1表示舵走了等效角+180°,轮速取反
static float steer_cosk[4] = {1.f, 1.f, 1.f, 1.f}; // cos³(舵角误差)轮速补偿系数

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                      // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb; // 舵轮解算后的各轮线速度(m/s),LimitChassisOutput中换算为转子rad/s

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .speed_PID = { // 驱动轮速度环,参数见dbg_c.wh.spd.*,可在线整定
                .Kp = 2.0f, // ref已修正为deg/s量纲,26×(1/57.3)≈0.45起步,架空在线微调
                .Ki = 0,   // 0
                .Kd = 0,   // 0
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 设置为开环，电机设定值由下面的功率控制设定，不走普通的pid
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };

    Motor_Init_Config_s chassis_steer_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .angle_PID = { // 舵向角度环(串级外环),参数见dbg_c.st.pid.ang.*,可在线整定
                .Kp = 155.0f,//35
                .Ki = 0.f,
                .Kd = 0.f,
                .IntegralLimit = 500.f,
                .MaxOut = 3000.f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
            },
            .speed_PID = { // 舵向速度环(内环,反馈单位deg/s),参数见dbg_c.st.pid.spd.*
                .Kp = 2.0f,
                .Ki = 0.f,
                .Kd = 0.f,
                .IntegralLimit = 3000.f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000.f,
                .Output_LPF_RC = 0.f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, // MA600绝对角度,连续化后按轮填入other_angle_feedback_ptr
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
        },
        .motor_type = M3508,
    };

    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    //使用功率控制的电机需要使用PowerControlInit()函数初始化,因为电机的控制方式不同
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_steer_motor_config.can_init_config.tx_id = 1;
    chassis_steer_motor_config.controller_param_init_config.other_angle_feedback_ptr = &steer_angle_cont[0]; // lf位(tx1,CS4):电机与磁编同轮,下标对应[lf,rf,lb,rb]中的lf
    chassis_steer_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    //motor_lf = PowerControlInit(&chassis_motor_config);
    motor_lf = DJIMotorInit(&chassis_motor_config);
    steer_motor_lf = DJIMotorInit(&chassis_steer_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_steer_motor_config.can_init_config.tx_id = 2;
    chassis_steer_motor_config.controller_param_init_config.other_angle_feedback_ptr = &steer_angle_cont[1]; // rf位(tx2,CS1):电机与磁编同轮,下标对应[lf,rf,lb,rb]中的rf
    chassis_steer_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    //motor_rf = PowerControlInit(&chassis_motor_config);
    motor_rf = DJIMotorInit(&chassis_motor_config);
    steer_motor_rf = DJIMotorInit(&chassis_steer_motor_config);


    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_steer_motor_config.can_init_config.tx_id = 3;
    chassis_steer_motor_config.controller_param_init_config.other_angle_feedback_ptr = &steer_angle_cont[2]; // lb位(tx3,CS3):电机与磁编同轮,下标对应[lf,rf,lb,rb]中的lb
    chassis_steer_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    //motor_lb = PowerControlInit(&chassis_motor_config);
    motor_lb = DJIMotorInit(&chassis_motor_config);
    steer_motor_lb = DJIMotorInit(&chassis_steer_motor_config);
    
    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_steer_motor_config.can_init_config.tx_id = 4;
    chassis_steer_motor_config.controller_param_init_config.other_angle_feedback_ptr = &steer_angle_cont[3]; // rb位(tx4,CS2):电机与磁编同轮,下标对应[lf,rf,lb,rb]中的rb
    chassis_steer_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    //motor_rb = PowerControlInit(&chassis_motor_config);
    motor_rb = DJIMotorInit(&chassis_motor_config);
    steer_motor_rb = DJIMotorInit(&chassis_steer_motor_config);

    // 按实际接线装配:下标[lf,rf,lb,rb] -> [ID1(tx1), ID2(tx2), ID3(tx3), ID4(tx4)]
    // 变量名与物理位置一致:steer_motor_lf(tx1)就是lf位的电机,以此类推
    steer_motor[0] = steer_motor_lf; // lf位 = tx1, 反馈cont[0](CS4)
    steer_motor[1] = steer_motor_rf; // rf位 = tx2, 反馈cont[1](CS1)
    steer_motor[2] = steer_motor_lb; // lb位 = tx3, 反馈cont[2](CS3)
    steer_motor[3] = steer_motor_rb; // rb位 = tx4, 反馈cont[3](CS2)


    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI

/* Buffer环暂未测试，逻辑是计算期望buffer与实际buffer的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1,
        .Ki = 0,
        .Kd = 0,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化

    // 跟随云台PID:反馈偏角(rad)→输出wz(rad/s),替换原二次律 wz=-K*θ|θ|
    PID_Init_Config_s follow_pid_conf = {
        .Kp = CHASSIS_FOLLOW_WZ_KP,
        .Ki = CHASSIS_FOLLOW_WZ_KI,
        .Kd = CHASSIS_FOLLOW_WZ_KD,
        .MaxOut = MAX_CHASSIS_WZ_RADPS,
        .IntegralLimit = CHASSIS_FOLLOW_WZ_ILIM,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    PIDInit(&chassis_follow_PID, &follow_pid_conf);
    dbg_c.flw.pid.kp = follow_pid_conf.Kp;
    dbg_c.flw.pid.ki = follow_pid_conf.Ki;
    dbg_c.flw.pid.kd = follow_pid_conf.Kd;
    dbg_c.flw.pid.mo = follow_pid_conf.MaxOut;
    dbg_c.flw.pid.il = follow_pid_conf.IntegralLimit;
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1, // 板间通信专线,与云台板fdcan1对接(见CAN分配表)
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),//接受云台给的控制指令
        .send_data_len = sizeof(Chassis_Upload_Data_s),//发送裁判系统的数据
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD

    // PID参数单一来源同步:代码里改PID只改上面两个config,上电自动覆盖dbg_c初值;
    // 之后EmberProbe在线改dbg_c仍然有效(下个控制周期经DebugUpdate写回电机实例)
    dbg_c.wh.spd.kp = chassis_motor_config.controller_param_init_config.speed_PID.Kp;
    dbg_c.wh.spd.ki = chassis_motor_config.controller_param_init_config.speed_PID.Ki;
    dbg_c.wh.spd.kd = chassis_motor_config.controller_param_init_config.speed_PID.Kd;
    dbg_c.wh.spd.mo = chassis_motor_config.controller_param_init_config.speed_PID.MaxOut;
    dbg_c.wh.spd.il = chassis_motor_config.controller_param_init_config.speed_PID.IntegralLimit;
    dbg_c.wh.spd.lpf = chassis_motor_config.controller_param_init_config.speed_PID.Output_LPF_RC;

    dbg_c.st.pid.ang.kp = chassis_steer_motor_config.controller_param_init_config.angle_PID.Kp;
    dbg_c.st.pid.ang.ki = chassis_steer_motor_config.controller_param_init_config.angle_PID.Ki;
    dbg_c.st.pid.ang.kd = chassis_steer_motor_config.controller_param_init_config.angle_PID.Kd;
    dbg_c.st.pid.ang.mo = chassis_steer_motor_config.controller_param_init_config.angle_PID.MaxOut;
    dbg_c.st.pid.ang.il = chassis_steer_motor_config.controller_param_init_config.angle_PID.IntegralLimit;

    dbg_c.st.pid.spd.kp = chassis_steer_motor_config.controller_param_init_config.speed_PID.Kp;
    dbg_c.st.pid.spd.ki = chassis_steer_motor_config.controller_param_init_config.speed_PID.Ki;
    dbg_c.st.pid.spd.kd = chassis_steer_motor_config.controller_param_init_config.speed_PID.Kd;
    dbg_c.st.pid.spd.mo = chassis_steer_motor_config.controller_param_init_config.speed_PID.MaxOut;
    dbg_c.st.pid.spd.il = chassis_steer_motor_config.controller_param_init_config.speed_PID.IntegralLimit;
    dbg_c.st.pid.spd.lpf = chassis_steer_motor_config.controller_param_init_config.speed_PID.Output_LPF_RC;
}

/**
 * @brief 舵轮运动学解算(替换原全向轮MecanumCalculate)
 *        每轮:合成平移+旋转线速度 → 轮速(模长,m/s)与舵向角(atan2);
 *        就近原则(误差wrap到±180°) + 最优角(误差>90°改走等效角,轮速取反) + cos³舵角误差压速
 *        移植参考: Rudder-Swerve-Control 的 chassic_rudder_preliminary_A_S_solution
 *                  与 Rudder_motor_relative_angle_control
 * @note  输出vt_*为轮线速度m/s,由LimitChassisOutput统一换算成转子rad/s;
 *        舵向目标在MA600连续角坐标系下给出,与舵向角度环反馈同坐标,天然免过圈处理
 */
static void SwerveCalculate()
{
    float vx = chassis_vx, vy = chassis_vy, wz = chassis_cmd_recv.wz;
    float vt[4];
    // 静止判据:输入全部趋零时锁舵(舵目标=当前角,轮速清零),防抖防耗功率
    uint8_t hold = (fabsf(vx) < STEER_LOW_SPEED_EPS && fabsf(vy) < STEER_LOW_SPEED_EPS &&
                    fabsf(wz) < STEER_LOW_SPEED_EPS);

    for (uint8_t i = 0; i < 4; i++) {
        if (chassis_centering) { // 回正期间舵向由SteerCenterUpdate接管,轮速保持0
            vt[i] = 0.f;
            continue;
        }

        if (hold) {
            steer_target_cont[i] = steer_angle_cont[i];
            steer_dir[i] = 1.f;
            steer_cosk[i] = 1.f;
            DJIMotorSetRef(steer_motor[i], steer_target_cont[i]);
            vt[i] = 0.f;
            continue;
        }

        // 1) 该轮处合成速度 = 平移 + wz×位置矢量的切向速度(右手系x前y左: v=(-wz*y, +wz*x))
        float vxi = vx - wz * wheel_pos_y[i];
        float vyi = vy + wz * wheel_pos_x[i];
        float speed = sqrtf(vxi * vxi + vyi * vyi);

        if (speed < STEER_LOW_SPEED_EPS) {
            // 合成速度趋零(旋转中心在本轮附近),保持上一舵角,本轮停转
            vt[i] = 0.f;
        } else {
            swerve_angle[i] = atan2f(vyi, vxi) * RAD_2_DEGREE; // 相对正前方,逆时针为正

            // 2) 目标舵角换算到MA600连续角坐标(steer_center_deg为舵指向正前方时的MA600读数)
            float target = steer_center_deg[i] + STEER_KIN_DIR * swerve_angle[i];
            float err = target - steer_angle_cont[i];
            while (err > 180.f)
                err -= 360.f;
            while (err < -180.f)
                err += 360.f;

            // 3) 最优角:误差>90°改走等效角(target±180°),轮速取反,舵永远只转劣弧
            if (fabsf(err) > 90.f) {
                err -= (err > 0.f) ? 180.f : -180.f;
                steer_dir[i] = -1.f;
            } else {
                steer_dir[i] = 1.f;
            }

            // 4) cos³补偿:舵未对准时按cos³(误差)压轮速,转向完成后恢复满速
            float e = fabsf(err);
            if (e > 90.f)
                e = 90.f;
            float cosv = arm_cos_f32(e * DEGREE_2_RAD);
            steer_cosk[i] = (fabsf(err) < STEER_DEADZONE_DEG) ? 1.f : cosv * cosv * cosv;

            // 5) 更新舵向角度环参考(连续角坐标+误差,走最短路径,与回正逻辑同款写法)
            steer_target_cont[i] = steer_angle_cont[i] + err;
            DJIMotorSetRef(steer_motor[i], steer_target_cont[i]);

            vt[i] = speed * steer_dir[i] * steer_cosk[i];
        }
        vt[i] *= wheel_dir_sign[i]; // 电机安装方向修正
    }
    vt_lf = vt[0];
    vt_rf = vt[1];
    vt_lb = vt[2];
    vt_rb = vt[3];
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;

    // 轮速vt_*为m/s,换算成转子角速度rad/s后再设定闭环参考(与speed_aps同量纲)
    // 驱动轮实际接线与舵向一致: lf=tx1, rf=tx2, lb=tx3, rb=tx4(变量名与物理位置一致,见ChassisInit)
    DJIMotorSetRef(motor_lf, WHEEL_V2ROTOR_W(vt_lf)); // lf位 = tx1(motor_lf)
    DJIMotorSetRef(motor_rf, WHEEL_V2ROTOR_W(vt_rf)); // rf位 = tx2(motor_rf)
    DJIMotorSetRef(motor_lb, WHEEL_V2ROTOR_W(vt_lb)); // lb位 = tx3(motor_lb)
    DJIMotorSetRef(motor_rb, WHEEL_V2ROTOR_W(vt_rb)); // rb位 = tx4(motor_rb)
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/**
 * @brief 舵向角连续化(unwrap) + 上电回正
 *        MA600单圈角在0/2π处回绕,直接做角度环反馈会在跳变处失控,
 *        故每个控制周期把单圈角差wrap到(-π,π]后累加成连续角;
 *        回正目标取离当前连续角最近的等效角,天然走最短路径
 * @note  每2ms在ChassisTask开头调用一次,必须先于MA600Task的更新节拍也无妨(读取的是最近一次采样)
 */
static void SteerCenterUpdate()
{
    // 1) 单圈角 -> 连续角
    for (uint8_t i = 0; i < 4; ++i)
    {
        float a = MA600GetAngleDeg(steer_ma600_idx[i]);
        if (!steer_unwrap_started)
        { // 首拍直接同步,避免把初始0°当成跳变
            steer_angle_cont[i] = a;
            steer_angle_prev[i] = a;
            if (i == 3)
                steer_unwrap_started = 1;
            continue;
        }
        float d = a - steer_angle_prev[i];
        if (d > 180.f)
            d -= 360.f;
        if (d < -180.f)
            d += 360.f;
        steer_angle_cont[i] += d;
        steer_angle_prev[i] = a;
    }

    if (!chassis_centering)
        return;

    // 2) 回正:目标取最短路径,轮毂速度参考置0
    static uint32_t start_ms = 0;
    if (start_ms == 0)
    {
        start_ms = DWT_GetTimeline_ms();
        LOGINFO("[chassis] steer centering start, now(deg): lf=[%d] rf=[%d] lb=[%d] rb=[%d]",
                (int)steer_angle_cont[0], (int)steer_angle_cont[1],
                (int)steer_angle_cont[2], (int)steer_angle_cont[3]);
    }

    uint8_t all_ok = 1;
    for (uint8_t i = 0; i < 4; ++i)
    {
        float err = steer_center_deg[i] - steer_angle_cont[i];
        while (err > 180.f)
            err -= 360.f;
        while (err < -180.f)
            err += 360.f;
        DJIMotorSetRef(steer_motor[i], steer_angle_cont[i] + err);
        if (err > STEER_CENTER_EPS || err < -STEER_CENTER_EPS)
            all_ok = 0;
    }

    // 3) 全部到位 或 超时(超时就锁死当前位置,防止编码器异常时疯转)
    if (all_ok || DWT_GetTimeline_ms() - start_ms > STEER_CENTER_TIMEOUT_MS)
    {
        if (!all_ok)
            for (uint8_t i = 0; i < 4; ++i)
                DJIMotorSetRef(steer_motor[i], steer_angle_cont[i]);
        chassis_centering = 0;
        LOGINFO("[chassis] steer centering %s", all_ok ? "done" : "timeout, hold position");
    }
}

/**
 * @brief 把舵向电机调参所需的中间量拍平成全局变量,便于EmberProbe直接watch
 * @note  在下个控制周期读到的值最多有5ms延迟(ChassisTask周期),调参足够用
 */
static void SteerDebugUpdate()
{
    for (uint8_t i = 0; i < 4; ++i)
    {
        dbg_c.st.ma600[i] = MA600GetAngleDeg(steer_ma600_idx[i]);
        if (steer_motor[i] == NULL)
            continue;
        PIDInstance *ang = &steer_motor[i]->motor_controller.angle_PID;
        PIDInstance *spd = &steer_motor[i]->motor_controller.speed_PID;
        // 在线整定:把dbg参数写回PID实例,EmberProbe改完下个周期(-5ms)生效
        // 角度环的Kp/Ki/Kd乘方向系数,把输出整体取反以适配电机与磁编的极性
        ang->Kp = dbg_c.st.dir[i] * dbg_c.st.pid.ang.kp;
        ang->Ki = dbg_c.st.dir[i] * dbg_c.st.pid.ang.ki;
        ang->Kd = dbg_c.st.dir[i] * dbg_c.st.pid.ang.kd;
        ang->MaxOut = dbg_c.st.pid.ang.mo;
        ang->IntegralLimit = dbg_c.st.pid.ang.il;
        spd->Kp = dbg_c.st.pid.spd.kp;
        spd->Ki = dbg_c.st.pid.spd.ki;
        spd->Kd = dbg_c.st.pid.spd.kd;
        spd->MaxOut = dbg_c.st.pid.spd.mo;
        spd->IntegralLimit = dbg_c.st.pid.spd.il;
        spd->Output_LPF_RC = dbg_c.st.pid.spd.lpf;
        dbg_c.st.ref[i] = ang->Ref;
        dbg_c.st.meas[i] = ang->Measure;
        dbg_c.st.err[i] = ang->Err;
        dbg_c.st.aout[i] = ang->Output;
        dbg_c.st.smeas[i] = spd->Measure;
        dbg_c.st.sout[i] = spd->Output;
        dbg_c.st.cur[i] = (float)steer_motor[i]->measure.real_current;
    }
    dbg_c.st.cent = (float)chassis_centering;
}

/**
 * @brief 把驱动轮速度环调参所需的中间量拍平成全局变量,便于EmberProbe直接watch
 * @note  与SteerDebugUpdate同款:每周期把dbg_c.wh.spd.*写回四个驱动轮PID实例,
 *        EmberProbe改完下个周期(-2ms)生效;四轮共用一套参数
 */
static void WheelDebugUpdate()
{
    // 下标[lf,rf,lb,rb]按物理位置装配: lf=tx1(motor_lf), rf=tx2(motor_rf), lb=tx3(motor_lb), rb=tx4(motor_rb)
    DJIMotorInstance *drive_motor[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (drive_motor[i] == NULL)
            continue;
        PIDInstance *spd = &drive_motor[i]->motor_controller.speed_PID;
        spd->Kp = dbg_c.wh.spd.kp;
        spd->Ki = dbg_c.wh.spd.ki;
        spd->Kd = dbg_c.wh.spd.kd;
        spd->MaxOut = dbg_c.wh.spd.mo;
        spd->IntegralLimit = dbg_c.wh.spd.il;
        spd->Output_LPF_RC = dbg_c.wh.spd.lpf;
        dbg_c.wh.ref[i] = spd->Ref;
        dbg_c.wh.meas[i] = spd->Measure;
        dbg_c.wh.out[i] = spd->Output;
    }
}

/**
 * @brief 跟随云台PID复位:清积分/微分等状态并刷新时间戳,
 *        避免非跟随模式下长时间不调用导致切回跟随时dt异常大或旧积分残留
 */
static void ChassisFollowPidReset(void)
{
    chassis_follow_PID.Pout = 0;
    chassis_follow_PID.Iout = 0;
    chassis_follow_PID.Dout = 0;
    chassis_follow_PID.ITerm = 0;
    chassis_follow_PID.Output = 0;
    chassis_follow_PID.Last_Output = 0;
    chassis_follow_PID.Last_Dout = 0;
    chassis_follow_PID.Last_Err = 0;
    chassis_follow_PID.Last_ITerm = 0;
    chassis_follow_PID.Last_Measure = chassis_cmd_recv.offset_angle * DEGREE_2_RAD;
    DWT_GetDeltaT(&chassis_follow_PID.DWT_CNT);
}

/**
 * @brief 跟随云台PID调试镜像:每周期把dbg_c.flw.pid写回PID实例(EmberProbe在线整定),
 *        并同步偏角反馈与上周期输出供观察
 */
static void ChassisFollowDebugUpdate(void)
{
    chassis_follow_PID.Kp = dbg_c.flw.pid.kp;
    chassis_follow_PID.Ki = dbg_c.flw.pid.ki;
    chassis_follow_PID.Kd = dbg_c.flw.pid.kd;
    chassis_follow_PID.MaxOut = dbg_c.flw.pid.mo;
    chassis_follow_PID.IntegralLimit = dbg_c.flw.pid.il;
    dbg_c.flw.off = chassis_cmd_recv.offset_angle * DEGREE_2_RAD;
    dbg_c.flw.out = chassis_follow_PID.Output;
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

    // 舵向角连续化+上电回正
    SteerCenterUpdate();
    SteerDebugUpdate(); // 同步调参用扁平变量(舵向)
    WheelDebugUpdate(); // 同步调参用扁平变量(驱动轮),并在线写回PID参数
    ChassisFollowDebugUpdate(); // 跟随云台PID在线调参写回与镜像
    if (chassis_centering)
    { // 回正期间忽略遥控指令,轮毂保持不动,舵向由回正逻辑控制
        chassis_cmd_recv.vx = 0;
        chassis_cmd_recv.vy = 0;
        chassis_cmd_recv.wz = 0;
        chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
    }

    //SetPowerLimit(referee_data->GameRobotState.chassis_power_limit);//设置功率限制
    // 遥控器急停:轮毂+舵向全部断电,优先级最高
    if (chassis_cmd_recv.estop)
    {
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
        DJIMotorStop(steer_motor[0]);
        DJIMotorStop(steer_motor[1]);
        DJIMotorStop(steer_motor[2]);
        DJIMotorStop(steer_motor[3]);
    }
    else if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 遥控器离线
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
        DJIMotorStop(steer_motor[0]);
        DJIMotorStop(steer_motor[1]);
        DJIMotorStop(steer_motor[2]);
        DJIMotorStop(steer_motor[3]);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
        DJIMotorEnable(steer_motor[0]);
        DJIMotorEnable(steer_motor[1]);
        DJIMotorEnable(steer_motor[2]);
        DJIMotorEnable(steer_motor[3]);
    }

    // 非跟随模式下复位跟随PID(清积分、刷新时间戳),避免切回跟随时dt异常大或旧积分残留
    if (chassis_cmd_recv.chassis_mode != CHASSIS_FOLLOW_GIMBAL_YAW || chassis_cmd_recv.estop)
        ChassisFollowPidReset();

    // 根据控制模式设定旋转速度,wz统一为rad/s
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: { // 跟随云台:PID输出wz(rad/s),反馈偏角rad、参考0,负反馈方向由PID符号自动保证
        if (chassis_cmd_recv.estop)
        {
            chassis_cmd_recv.wz = 0;
            break;
        }
        float offset_rad = chassis_cmd_recv.offset_angle * DEGREE_2_RAD;
        chassis_cmd_recv.wz = PIDCalculate(&chassis_follow_PID, offset_rad, 0.0f);
        break;
    }
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;转速为MAX_CHASSIS_WZ_RADPS,后续增加不规则的变速策略
        chassis_cmd_recv.wz = MAX_CHASSIS_WZ_RADPS;
        break;
    default:
        break;
    }
    // wz限幅:跟随误差大时的瞬态输出与自旋转速都受此约束
    LIMIT_MIN_MAX(chassis_cmd_recv.wz, -MAX_CHASSIS_WZ_RADPS, MAX_CHASSIS_WZ_RADPS);

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 根据控制模式进行舵轮运动学解算,计算各轮轮速与舵向角
    SwerveCalculate();

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    chassis_feedback_data.chassis_gz = Chassis_IMU_data->Gyro[2]; // 底盘自旋角速度(rad/s),云台大yaw小陀螺前馈用
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}