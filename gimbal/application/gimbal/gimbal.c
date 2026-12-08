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
#define PITCH_GRAVITY_FF_K (0.6f)

// 小yaw解耦前馈增益(电压/N·m):大yaw期望力矩×k叠加到小yaw电压输出,抵消大yaw加速时对枪管的耦合拖拽,
// 符号含在k中(先0起调,抓τ与小yaw速度环输出的相关性定符号:补偿分量与τ同向k取正,反向取负),再从小到大整定幅值
#define YAW_SMALL_COUPLE_FF_K (0.0f)

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *yaw_big_motor, *pitch_motor;
static DJIMotorInstance *yaw_small_motor;        // 小yaw(GM6020,FDCAN2 ID4),大小yaw协同的内环
static float yaw_small_angle_fb, yaw_small_gyro_fb;  // 小yaw专用IMU反馈缓冲:rad量纲,GYRO2GIMBAL_DIR_YAW_SMALL方向系数生效于此(与大yaw缓冲独立,符号各自验证)
static float yaw_big_rel_angle_fb; // 大yaw归中环角度反馈:小yaw编码器相对偏角(rad),0=小yaw机械中位
static float yaw_big_center_ref;       // 大yaw角度环参考(rad,目标偏角):由参考生成PID根据偏角给出,替代原硬死区
static PIDInstance yaw_big_center_pid; // 大yaw参考生成PID:Err=偏角,ref=Kp×偏角(弱归中弹簧),限幅=允许偏角范围
static float yaw_small_ff;         // 大yaw力矩前馈到小yaw输出的电压指令,叠加在小yaw速度环之后

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

static float pitch_gravity_ff; // pitch重力前馈力矩(N·m),= dbg_pitch_gravity_ff_k * cos(IMU Pitch)

// 带方向系数的IMU反馈缓冲:robot_def.h的GYRO2GIMBAL_DIR_*宏生效于此,
// 电机闭环只读这些缓冲,实测轴向/符号反了改宏即可,不用动控制代码
static float yaw_big_gyro_fb, pitch_gyro_fb;   // 速度反馈(Gyro,rad/s)
static float yaw_big_angle_fb, pitch_angle_fb; // 角度反馈(YawTotalAngle/Pitch,rad)

// EmberProbe调试镜像变量:堆指针(pitch_motor/gimba_IMU_data)无法被采样工具解引用,
// 在任务中把关键字段镜像到这些static变量上供监视采样
static volatile float dbg_pitch_ref;       // pitch角度环参考值(已换算为IMU原始角度制°,与dbg_pitch_angle同量纲可直接叠加)
static volatile float dbg_pitch_gyro;      // IMU Gyro[0] 速度反馈
static volatile float dbg_pitch_output;    // 速度环PID输出(力矩指令)
static volatile float dbg_pitch_torque;    // 电机实际力矩反馈
static volatile float dbg_pitch_err;       // 速度环误差
static volatile float dbg_pitch_iterm;     // 速度环积分项
static volatile float dbg_pitch_angle;     // IMU Pitch角度
static volatile Motor_Working_Type_e dbg_pitch_stop; // 使能状态

// pitch电机PID参数镜像(双向同步):GimbalInit时从pitch_motor实例读入初值,GimbalTask每周期写回,
// EmberProbe修改镜像变量后下一周期即生效,实现在线调参
static volatile float dbg_pitch_speed_kp, dbg_pitch_speed_ki, dbg_pitch_speed_kd; // pitch速度环PID增益
static volatile float dbg_pitch_speed_maxout, dbg_pitch_speed_ilim;               // pitch速度环输出限幅/积分限幅
static volatile float dbg_pitch_angle_kp, dbg_pitch_angle_ki, dbg_pitch_angle_kd; // pitch角度环PID增益
static volatile float dbg_pitch_angle_maxout, dbg_pitch_angle_ilim;               // pitch角度环输出限幅/积分限幅
static volatile float dbg_pitch_gravity_ff_k; // pitch重力前馈增益(N·m),在线可调,静止时调到dbg_pitch_output均值≈0
static volatile float dbg_pitch_gravity_ff;   // pitch重力前馈实际输出力矩(N·m),=k*cos(IMU Pitch),叠加在速度环输出之后(不经过speed_PID.Output)
static volatile float dbg_pitch_angle_err;    // pitch角度环误差(rad)
static volatile float dbg_pitch_angle_out;    // pitch角度环输出(=速度环参考,rad/s)

// yaw轴调试镜像(DM4310,输出为力矩量纲)
static volatile float dbg_yaw_big_ref;       // 速度环参考(rad/s,单环调试时=摇杆直接映射)
static volatile float dbg_yaw_big_gyro;      // IMU Gyro[2] 速度反馈(rad/s)
static volatile float dbg_yaw_big_output;    // 速度环输出(力矩指令,N·m)
static volatile float dbg_yaw_big_angle;     // IMU YawTotalAngle(rad),仅观察用
static volatile float dbg_yaw_big_rel_angle; // 小yaw编码器相对偏角(rad),归中环的角度反馈
static volatile float dbg_yaw_small_ecd;     // 小yaw编码器原始值(0~8191),用于标定YAW_SMALL_CENTER_ECD
static volatile float dbg_yaw_big_ff;        // 大yaw力矩前馈到小yaw输出的电压值
static volatile float dbg_yaw_big_ff_k;      // 前馈系数(电压/N·m),0起调,在线整定
static volatile float dbg_yaw_big_angle_out; // 角度环输出(=速度参考,rad/s)
static volatile float dbg_yaw_big_current;   // 实际力矩反馈(N·m)
static volatile Motor_Working_Type_e dbg_yaw_big_stop; // 使能状态
// yaw参数镜像(双向同步,同pitch机制)
static volatile float dbg_yaw_big_speed_kp, dbg_yaw_big_speed_ki, dbg_yaw_big_speed_kd; // yaw速度环增益
static volatile float dbg_yaw_big_angle_kp, dbg_yaw_big_angle_ki, dbg_yaw_big_angle_kd; // yaw角度环增益(串级启用后用)
static volatile float dbg_yaw_big_angle_maxout; // yaw角度环输出限幅(速度参考rad/s)
static volatile float dbg_yaw_big_center_ref;    // 大yaw参考生成PID输出(目标偏角,rad)
static volatile float dbg_yaw_big_center_kp;     // 参考生成系数(1=完全放任,0=硬追0)
static volatile float dbg_yaw_big_center_maxout; // 参考限幅(=允许偏角范围rad)

// 小yaw调试镜像(GM6020,IMU反馈,rad量纲,输出为电压指令)
static volatile float dbg_yaw_small_ref;       // 角度环参考
static volatile float dbg_yaw_small_angle;     // IMU多圈角(rad)
static volatile float dbg_yaw_small_gyro;      // IMU角速度(rad/s)
static volatile float dbg_yaw_small_angle_out; // 角度环输出(=速度参考,rad/s)
static volatile float dbg_yaw_small_output;    // 速度环输出(电压指令,上限20000)
static volatile float dbg_yaw_small_iterm;     // 速度环积分项(观察静摩擦突破:憋住时持续增长,起步后回落)
// 小yaw参数镜像(双向同步)
static volatile float dbg_yaw_small_speed_kp, dbg_yaw_small_speed_ki, dbg_yaw_small_speed_kd;
static volatile float dbg_yaw_small_angle_kp;
static volatile float dbg_yaw_small_angle_maxout; // 角度环输出限幅(速度参考rad/s),调参期压低防参考跑飞后猛转

void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    Motor_Init_Config_s yaw_small_motor_config = {
        .can_init_config = {
            .can_handle = &hcan3, // FDCAN3
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 28,       // 角度环起步值(1/s),输出为速度参考(rad/s),在线整定
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 10, 
            },
            .speed_PID = {
                .Kp = 770, //770  // 电压/(rad/s),保守起步(约编码器版28%增益),手掰调到阻尼均匀无啸叫后收紧
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5000,
                .MaxOut = 20000, // GM6020电压指令限幅
            },
            .other_angle_feedback_ptr = &yaw_small_angle_fb,
            .other_speed_feedback_ptr = &yaw_small_gyro_fb,
            .current_feedforward_ptr = &yaw_small_ff, // 大yaw力矩前馈通道
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP, // 串级:角度环(IMU多圈角)→速度环(IMU角速度)→电压
            .feedforward_flag = CURRENT_FEEDFORWARD,    // 大yaw力矩前馈叠加到小yaw电压输出
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, 
        },
        .motor_type = GM6020,
    };

    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
            .rx_id = 0,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 23.0f, // 角度环输出为速度参考(rad/s);原0.6按"度误差"整定,反馈改rad后×57.3等效(物理行为不变)
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 1,
                .MaxOut = 20, // 速度参考限幅(rad/s)
            },
            .speed_PID = {
                .Kp = 1.2f,//1.2ff
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5,
                .MaxOut = 5, // 力矩限幅(N·m),DM4310最大10
            },
            .other_angle_feedback_ptr = &yaw_big_rel_angle_fb, // 归中环:反馈=小yaw编码器相对偏角,参考=参考生成PID输出(见GimbalTask)
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED, // 速度环用DM自身编码器,避免IMU把小yaw动作混进大yaw速度反馈
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP, // 串级:偏角环(小yaw编码器)→速度环(DM编码器)→力矩
            // 速度反馈改为电机自身编码器后须用NORMAL:REVERSE会把输出取反,速度环变正反馈飞转
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = DM4310,
    };
    
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
            .rx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 28.0f, 
                .Ki = 0, 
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
    dbg_pitch_speed_kp = pitch_motor->speed_PID.Kp;
    dbg_pitch_speed_ki = pitch_motor->speed_PID.Ki;
    dbg_pitch_speed_kd = pitch_motor->speed_PID.Kd;
    dbg_pitch_speed_maxout = pitch_motor->speed_PID.MaxOut;
    dbg_pitch_speed_ilim = pitch_motor->speed_PID.IntegralLimit;
    dbg_pitch_angle_kp = pitch_motor->angle_PID.Kp;
    dbg_pitch_angle_ki = pitch_motor->angle_PID.Ki;
    dbg_pitch_angle_kd = pitch_motor->angle_PID.Kd;
    dbg_pitch_angle_maxout = pitch_motor->angle_PID.MaxOut;
    dbg_pitch_angle_ilim = pitch_motor->angle_PID.IntegralLimit;
    dbg_pitch_gravity_ff_k = PITCH_GRAVITY_FF_K; // 重力前馈增益初值(robot_def.h),上电后仍可用EmberProbe在线微调

    // yaw参数镜像读入初值(同pitch机制,此后以镜像为准)
    dbg_yaw_big_speed_kp = yaw_big_motor->speed_PID.Kp;
    dbg_yaw_big_speed_ki = yaw_big_motor->speed_PID.Ki;
    dbg_yaw_big_speed_kd = yaw_big_motor->speed_PID.Kd;
    dbg_yaw_big_angle_kp = yaw_big_motor->angle_PID.Kp;
    dbg_yaw_big_angle_ki = yaw_big_motor->angle_PID.Ki;
    dbg_yaw_big_angle_kd = yaw_big_motor->angle_PID.Kd;
    dbg_yaw_big_angle_maxout = yaw_big_motor->angle_PID.MaxOut;
    dbg_yaw_big_ff_k = YAW_SMALL_COUPLE_FF_K; // 符号与幅值均含在宏中,0起调,上电后仍可EmberProbe在线微调

    // 大yaw参考生成PID:Err=偏角,输出=Kp×偏角,Kp<1为弱归中弹簧,输出限幅=允许偏角范围(超范围强拉回边界)
    PID_Init_Config_s yaw_big_center_config = {
        .Kp = YAW_BIG_CENTER_KP,
        .Ki = 0,
        .Kd = 0,
        .MaxOut = YAW_BIG_CENTER_RANGE,
        .DeadBand = 0,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
        .IntegralLimit = 0,
    };
    PIDInit(&yaw_big_center_pid, &yaw_big_center_config);
    dbg_yaw_big_center_kp = yaw_big_center_pid.Kp;
    dbg_yaw_big_center_maxout = yaw_big_center_pid.MaxOut;

    // 小yaw参数镜像读入初值(同yaw机制,DJI电机PID嵌套在motor_controller下)
    dbg_yaw_small_speed_kp = yaw_small_motor->motor_controller.speed_PID.Kp;
    dbg_yaw_small_speed_ki = yaw_small_motor->motor_controller.speed_PID.Ki;
    dbg_yaw_small_speed_kd = yaw_small_motor->motor_controller.speed_PID.Kd;
    dbg_yaw_small_angle_kp = yaw_small_motor->motor_controller.angle_PID.Kp;
    dbg_yaw_small_angle_maxout = yaw_small_motor->motor_controller.angle_PID.MaxOut;

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/**
 * @brief 大yaw偏角归中环:由小yaw编码器相对偏角生成大yaw角度参考并下发
 *        替代原硬死区:measure传0使Err=偏角,输出ref=Kp×偏角(符号帧与反馈一致);
 *        角度环误差=ref-偏角=(Kp-1)×偏角:偏角小时弱弹簧(1-Kp)缓拉,偏角使ref触到±MaxOut后强拉回边界(=允许偏角范围);
 *        Kp=1完全放任(ref=偏角,误差恒0),Kp=0硬追0;仅使能模式下发,停止模式不出力
 */
static void YawBigCenterUpdate()
{
    yaw_big_center_ref = PIDCalculate(&yaw_big_center_pid, 0.0f, yaw_big_rel_angle_fb);
    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE)
        DMMotorSetRef(yaw_big_motor, yaw_big_center_ref);
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    DMMotorEnable(pitch_motor);
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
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
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // pitch角度参考(rad),robot_cmd中做角度增量和软件限位
            DJIMotorSetRef(yaw_small_motor, gimbal_cmd_recv.yaw_small); // 小yaw角度参考(rad),robot_cmd中摇杆角度增量,松手保持当前指向
            break;
        // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
        case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
            DMMotorEnable(yaw_big_motor);
            DMMotorEnable(pitch_motor);
            DJIMotorEnable(yaw_small_motor);
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // pitch角度参考(rad),robot_cmd中做角度增量和软件限位
            DJIMotorSetRef(yaw_small_motor, gimbal_cmd_recv.yaw_small); // 小yaw角度参考(rad),robot_cmd中摇杆角度增量,松手保持当前指向
            break;
        default:
            break;  
    }


    // 设置反馈数据,主要是imu和yaw的ecd
    // 先更新带方向系数的IMU反馈缓冲,电机闭环与dbg镜像统一读缓冲
    yaw_big_gyro_fb = GYRO2GIMBAL_DIR_YAW_BIG * gimba_IMU_data->Gyro[2];
    pitch_gyro_fb   = GYRO2GIMBAL_DIR_PITCH * gimba_IMU_data->Gyro[0];
    // 注意:QEKF的YawTotalAngle/Pitch为度(内部已乘57.2958),而Gyro为rad/s、ref为rad,角度反馈必须×0.0174533对齐量纲
    yaw_big_angle_fb   = GYRO2GIMBAL_DIR_YAW_BIG * gimba_IMU_data->YawTotalAngle * 0.0174532925f; // 度→rad
    pitch_angle_fb = GYRO2GIMBAL_DIR_PITCH * gimba_IMU_data->Pitch * 0.0174532925f;       // 度→rad
    yaw_small_angle_fb = GYRO2GIMBAL_DIR_YAW_SMALL * gimba_IMU_data->YawTotalAngle * 0.0174532925f; // 度→rad,与ref同量纲
    yaw_small_gyro_fb  = GYRO2GIMBAL_DIR_YAW_SMALL * gimba_IMU_data->Gyro[2]; // 已是rad/s
    
    // 大yaw归中环反馈:小yaw编码器相对大yaw的偏角,折算成rad并按±180°展开(0=机械中位)
    int32_t yaw_small_rel_ecd = (int32_t)yaw_small_motor->measure.ecd - YAW_SMALL_CENTER_ECD;
    if (yaw_small_rel_ecd > 4096)
        yaw_small_rel_ecd -= 8192;
    else if (yaw_small_rel_ecd < -4096)
        yaw_small_rel_ecd += 8192;
    float yaw_big_rel_rad = YAW_BIG_REL2GIMBAL_DIR * (float)yaw_small_rel_ecd * ECD_ANGLE_COEF_DJI * 0.0174532925f;
    yaw_big_rel_angle_fb = yaw_big_rel_rad;
    // 大yaw归中环:生成参考并下发(详见YawBigCenterUpdate注释)
    YawBigCenterUpdate();
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    // DM反馈为电机轴弧度(±12.5rad的PMAX窗口,皮带减速比YAW_BELT_REDUCTION),折算到输出轴后转0~360°供底盘跟随;
    // position到达PMAX边界会回绕(±25rad跳变),先累加展开成连续角,否则小陀螺时单圈角每次回绕跳变125°导致跟随抖动
    static float yaw_big_last_position, yaw_big_angle_cont;
    float yaw_delta = yaw_big_motor->measure.position - yaw_big_last_position;
    if (yaw_delta > DM_P_MAX) // 单周期正常增量远小于半窗口,超过即视为回绕
        yaw_delta -= (DM_P_MAX - DM_P_MIN);
    else if (yaw_delta < DM_P_MIN)
        yaw_delta += (DM_P_MAX - DM_P_MIN);
    yaw_big_angle_cont += yaw_delta;
    yaw_big_last_position = yaw_big_motor->measure.position;
    float yaw_deg = fmodf(yaw_big_angle_cont / YAW_BELT_REDUCTION * 57.29578f, 360.0f);
    if (yaw_deg < 0)
        yaw_deg += 360.0f;
    gimbal_feedback_data.yaw_motor_single_round_angle = (uint16_t)yaw_deg;

    // 更新调试镜像变量
    dbg_pitch_ref = -pitch_motor->pid_ref / 0.0174532925f; // 换算帧rad→IMU原始角度制(°),与dbg_pitch_angle同帧同量纲,便于波形对比
    dbg_pitch_gyro = pitch_gyro_fb;
    dbg_pitch_output = pitch_motor->speed_PID.Output;
    dbg_pitch_torque = pitch_motor->measure.torque;
    dbg_pitch_err = pitch_motor->speed_PID.Err;
    dbg_pitch_iterm = pitch_motor->speed_PID.ITerm;
    dbg_pitch_angle = gimba_IMU_data->Pitch;
    dbg_pitch_stop = pitch_motor->stop_flag;
    dbg_pitch_angle_err = pitch_motor->angle_PID.Err;
    dbg_pitch_angle_out = pitch_motor->angle_PID.Output;

    // yaw调试镜像更新
    dbg_yaw_big_ref = yaw_big_motor->pid_ref; // 参考生成PID输出(目标偏角,不再是恒0)
    dbg_yaw_big_gyro = yaw_big_gyro_fb;
    dbg_yaw_big_output = yaw_big_motor->speed_PID.Output;
    dbg_yaw_big_angle = yaw_big_angle_fb;
    dbg_yaw_big_rel_angle = yaw_big_rel_angle_fb; // 原始相对偏角(死区已移除,不再做映射)
    dbg_yaw_small_ecd = (float)yaw_small_motor->measure.ecd;
    dbg_yaw_big_angle_out = yaw_big_motor->angle_PID.Output; // 角度环输出=速度环的速度参考
    dbg_yaw_big_current = yaw_big_motor->measure.torque; // 力矩(N·m),不是电流
    dbg_yaw_big_stop = yaw_big_motor->stop_flag;
    dbg_yaw_big_center_ref = yaw_big_center_ref; // 参考生成PID输出(目标偏角)

    // 小yaw调试镜像更新(IMU世界系反馈,rad量纲)
    dbg_yaw_small_ref = -yaw_small_motor->motor_controller.pid_ref;
    dbg_yaw_small_angle = yaw_small_angle_fb;
    dbg_yaw_small_gyro = yaw_small_gyro_fb;
    dbg_yaw_small_angle_out = yaw_small_motor->motor_controller.angle_PID.Output;
    dbg_yaw_small_output = yaw_small_motor->motor_controller.speed_PID.Output;
    dbg_yaw_small_iterm = yaw_small_motor->motor_controller.speed_PID.Iout;

    // yaw参数写回(同pitch机制)
    yaw_big_motor->speed_PID.Kp = dbg_yaw_big_speed_kp;
    yaw_big_motor->speed_PID.Ki = dbg_yaw_big_speed_ki;
    yaw_big_motor->speed_PID.Kd = dbg_yaw_big_speed_kd;
    yaw_big_motor->angle_PID.Kp = dbg_yaw_big_angle_kp;
    yaw_big_motor->angle_PID.Ki = dbg_yaw_big_angle_ki;
    yaw_big_motor->angle_PID.Kd = dbg_yaw_big_angle_kd;
    yaw_big_motor->angle_PID.MaxOut = dbg_yaw_big_angle_maxout;

    // 大yaw参考生成PID参数写回(同镜像机制)
    yaw_big_center_pid.Kp = dbg_yaw_big_center_kp;
    yaw_big_center_pid.MaxOut = dbg_yaw_big_center_maxout;

    // 小yaw参数写回
    yaw_small_motor->motor_controller.speed_PID.Kp = dbg_yaw_small_speed_kp;
    yaw_small_motor->motor_controller.speed_PID.Ki = dbg_yaw_small_speed_ki;
    yaw_small_motor->motor_controller.speed_PID.Kd = dbg_yaw_small_speed_kd;
    yaw_small_motor->motor_controller.angle_PID.Kp = dbg_yaw_small_angle_kp;
    yaw_small_motor->motor_controller.angle_PID.MaxOut = dbg_yaw_small_angle_maxout;

    // pitch重力前馈与小yaw解耦前馈均已移至GimbalFeedforwardUpdate(),以1kHz刷新(见该函数注释)

    // PID参数写回:EmberProbe修改镜像值后,下一控制周期生效
    pitch_motor->speed_PID.Kp = dbg_pitch_speed_kp;
    pitch_motor->speed_PID.Ki = dbg_pitch_speed_ki;
    pitch_motor->speed_PID.Kd = dbg_pitch_speed_kd;
    pitch_motor->speed_PID.MaxOut = dbg_pitch_speed_maxout;
    pitch_motor->speed_PID.IntegralLimit = dbg_pitch_speed_ilim;
    pitch_motor->angle_PID.Kp = dbg_pitch_angle_kp;
    pitch_motor->angle_PID.Ki = dbg_pitch_angle_ki;
    pitch_motor->angle_PID.Kd = dbg_pitch_angle_kd;
    pitch_motor->angle_PID.MaxOut = dbg_pitch_angle_maxout;
    pitch_motor->angle_PID.IntegralLimit = dbg_pitch_angle_ilim;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}

/* 云台前馈统一1kHz刷新(原先在200Hz的GimbalTask中计算,刷新慢导致前馈阶梯化、延迟最大5ms):
 * 1. pitch重力前馈:K*cos(IMU Pitch),力矩量纲,由DMMotorControl叠加在速度环输出之后
 * 2. 大yaw→小yaw解耦前馈:大yaw输出力矩按系数反向叠加到小yaw电压输出,抵消大yaw转动对枪管的拖拽,
 *    依赖本拍DMMotorControl算出的yaw_big速度环输出,故须在MotorControlTask之后调用;
 *    两者均在下一拍电机控制中读取使用,陈旧度1ms封顶 */
void GimbalFeedforwardUpdate()
{
    pitch_gravity_ff = dbg_pitch_gravity_ff_k * cosf(gimba_IMU_data->Pitch * 0.0174532925f); // Pitch为度,转弧度后取cos
    dbg_pitch_gravity_ff = pitch_gravity_ff; // 镜像供EmberProbe观察实际前馈力矩
    yaw_small_ff = dbg_yaw_big_ff_k * yaw_big_motor->speed_PID.Output; // 大yaw期望力矩→小yaw电压,符号含在k中
    dbg_yaw_big_ff = yaw_small_ff;
}
