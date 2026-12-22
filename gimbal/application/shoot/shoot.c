#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 摩擦轮与拨盘电机

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

/* 摩擦轮M3508已拆除减速箱,C620直接控制转子,故用转子转速(rpm)标定更直观
   DJIMotor速度单位为deg/s, 1rpm = 360deg/60s = 6deg/s */
#define FRICTION_RPM_2_APS(rpm) ((rpm) * 6.0f)

/* 调试镜像变量(volatile,可被调试器/EmberProbe在线读写),风格同gimbal.c */
// cmd下发的状态镜像(枚举值转float,Watch窗口直接观察)
static volatile float dbg_shoot_mode, dbg_friction_mode, dbg_load_mode;
static volatile float dbg_bullet_speed, dbg_shoot_rate;
// 摩擦轮运行镜像
static volatile float dbg_friction_ref;                                      // 速度参考(angle per sec)
static volatile float dbg_friction_l_speed, dbg_friction_r_speed;            // 实际角速度(度/秒)
static volatile float dbg_friction_output;                                   // 速度环输出
static volatile float dbg_friction_stop;                                     // 使能状态
// 拨盘运行镜像
static volatile float dbg_loader_ref;              // 最外层闭环参考(速度环:deg/s,角度环:deg)
static volatile float dbg_loader_speed;            // 实际角速度(度/秒)
static volatile float dbg_loader_total_angle;      // 多圈总角度(度)
static volatile float dbg_loader_output;           // 速度环输出
static volatile float dbg_loader_stop;             // 使能状态
// 摩擦轮速度环PID参数镜像(在线整定)
static volatile float dbg_friction_speed_kp, dbg_friction_speed_ki, dbg_friction_speed_kd;
static volatile float dbg_friction_speed_maxout, dbg_friction_speed_ilim;
// 拨盘PID参数镜像(在线整定)
static volatile float dbg_loader_speed_kp, dbg_loader_speed_ki, dbg_loader_speed_kd;
static volatile float dbg_loader_speed_maxout, dbg_loader_speed_ilim;
static volatile float dbg_loader_angle_kp, dbg_loader_angle_ki, dbg_loader_angle_kd;
static volatile float dbg_loader_angle_maxout;

/* ---------------- 卡弹检测有限状态机 ----------------
   外层卡弹状态机内嵌发射机构控制状态机:
   常规  : 发射机构正常运行,监测拨盘转矩电流,超限进入嫌疑
   嫌疑  : 发射机构继续正常运行,持续超限超过嫌疑时间则确认,电流回落则回常规(滞环去抖,滤除单发/起步的电流尖峰)
   确认  : 拨盘切速度环反转退弹,随即进入处理
   处理  : 维持反转退弹,超过处理时间回常规
   确认/处理态下卡弹状态机接管拨盘,覆盖cmd下发的拨弹指令 */
/* 卡弹有限状态机的四个状态(仅shoot.c内部使用,不对外暴露) */
typedef enum
{
    JAM_NORMAL = 0,  // 常规:发射机构正常运行,监测拨盘转矩电流
    JAM_SUSPECT,     // 嫌疑:电流超限开始计时,回落则回常规,持续超限则确认
    JAM_CONFIRM,     // 确认:判定卡弹,切速度环反转退弹
    JAM_PROCESS,     // 处理:维持反转退弹,超时回常规
} Jam_State_e;

static Jam_State_e jam_state = JAM_NORMAL;
static float jam_state_time = 0; // 进入当前状态的时刻(ms)

// 卡弹检测参数(volatile,可经调试器在线整定)
// 电流换算:C610转矩电流反馈±10000对应±10A,real_current为原始码盘值
static volatile float jam_current_threshold = 4.0f;                      // 卡弹判定电流阈值(A)
static volatile float jam_suspect_time = 300;                            // 嫌疑态持续时间阈值(ms)
static volatile float jam_reverse_speed = 10800;                         // 反转退弹速度(deg/s),源代码Strumming(-1800rpm)×6换算
static volatile float jam_process_time = 200;                            // 处理态持续时间阈值(ms)

// 卡弹调试镜像
static volatile float dbg_jam_state;      // 当前状态(0常规/1嫌疑/2确认/3处理)
static volatile float dbg_loader_current; // 拨盘转矩电流(A)

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, // 20
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 2,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 4; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 7, // 10
                .Ki = 1.5, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 10000,
            },
            .current_PID = {
                .Kp = 0.6, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 10000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);

    // 调试镜像初始化(上电后可通过EmberProbe修改镜像值,下个控制周期生效)
    dbg_friction_speed_kp = friction_l->motor_controller.speed_PID.Kp;
    dbg_friction_speed_ki = friction_l->motor_controller.speed_PID.Ki;
    dbg_friction_speed_kd = friction_l->motor_controller.speed_PID.Kd;
    dbg_friction_speed_maxout = friction_l->motor_controller.speed_PID.MaxOut;
    dbg_friction_speed_ilim = friction_l->motor_controller.speed_PID.IntegralLimit;
    dbg_loader_speed_kp = loader->motor_controller.speed_PID.Kp;
    dbg_loader_speed_ki = loader->motor_controller.speed_PID.Ki;
    dbg_loader_speed_kd = loader->motor_controller.speed_PID.Kd;
    dbg_loader_speed_maxout = loader->motor_controller.speed_PID.MaxOut;
    dbg_loader_speed_ilim = loader->motor_controller.speed_PID.IntegralLimit;
    dbg_loader_angle_kp = loader->motor_controller.angle_PID.Kp;
    dbg_loader_angle_ki = loader->motor_controller.angle_PID.Ki;
    dbg_loader_angle_kd = loader->motor_controller.angle_PID.Kd;
    dbg_loader_angle_maxout = loader->motor_controller.angle_PID.MaxOut;

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 卡弹检测有限状态机,由ShootTask()调用 */
static void JamFSMUpdate()
{
    float now = DWT_GetTimeline_ms();
    float current_a = loader->measure.real_current / 1000.0f; // C610:±10000对应±10A,换算成安培

    // 急停时复位状态机(电机已无力,监测无意义)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        jam_state = JAM_NORMAL;
        dbg_jam_state = (float)jam_state;
        dbg_loader_current = current_a;
        return;
    }

    switch (jam_state)
    {
    case JAM_NORMAL: // 常规态:发射机构正常运行,监测电流,超限进入嫌疑开始计时
        if (current_a > jam_current_threshold)
        {
            jam_state = JAM_SUSPECT;
            jam_state_time = now;
        }
        break;
    case JAM_SUSPECT: // 嫌疑态:持续超限超时则确认,电流回落则回常规
        if (current_a <= jam_current_threshold)
        {
            jam_state = JAM_NORMAL;
        }
        else if (now - jam_state_time > jam_suspect_time)
        {
            jam_state = JAM_CONFIRM;
        }
        break;
    case JAM_CONFIRM: // 确认态:切速度环反转退弹,随即进入处理态
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, -jam_reverse_speed); // 负方向为退弹方向
        jam_state = JAM_PROCESS;
        jam_state_time = now;
        break;
    case JAM_PROCESS: // 处理态:维持反转退弹等待恢复,超时回常规
        if (now - jam_state_time > jam_process_time)
        {
            jam_state = JAM_NORMAL;
        }
        break;
    default: // 未知状态,复位
        jam_state = JAM_NORMAL;
        break;
    }

    dbg_jam_state = (float)jam_state;
    dbg_loader_current = current_a;
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
    // if (hibernate_time + dead_time > DWT_GetTimeline_ms())
    //     return;

    // 卡弹检测状态机更新(急停时内部会自行复位)
    JamFSMUpdate();

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    // 确认/处理态下拨盘由卡弹状态机接管,跳过正常拨弹控制;常规/嫌疑态正常内嵌运行
    if (jam_state <= JAM_SUSPECT)
    {
        switch (shoot_cmd_recv.load_mode)
        {
        // 停止拨盘
        case LOAD_STOP:
            DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
            DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
            break;
        // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
        case LOAD_1_BULLET:                                                                    // 激活能量机关/干扰对方用,英雄用.
            DJIMotorOuterLoop(loader, ANGLE_LOOP);                                             // 切换到角度环
            DJIMotorSetRef(loader, loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE);      // 控制量增加一发弹丸的角度
            hibernate_time = DWT_GetTimeline_ms();                                             // 记录触发指令的时间
            dead_time = 150;                                                                   // 完成1发弹丸发射的时间
            break;
        // 三连发,如果不需要后续可能删除
        case LOAD_3_BULLET:
            DJIMotorOuterLoop(loader, ANGLE_LOOP);                                             // 切换到角度环
            DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE);  // 增加3发
            hibernate_time = DWT_GetTimeline_ms();                                             // 记录触发指令的时间
            dead_time = 300;                                                                   // 完成3发弹丸发射的时间
            break;
        // 连发模式,对速度闭环,射频由cmd下发(shoot_rate,单位Hz)
        case LOAD_BURSTFIRE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
            // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
            break;
        // 拨盘反转,对速度闭环
        // 卡弹检测见JamFSMUpdate(),通过拨盘转矩电流判断
        case LOAD_REVERSE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            // ...
            break;
        default:
            while (1)
                ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
        }
    }

    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,单位为转子rpm,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        case SMALL_AMU_18:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        case SMALL_AMU_30:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        default: // 当前为了调试设定的默认值,还没有加入裁判系统无法读取弹速
            DJIMotorSetRef(friction_l, FRICTION_RPM_2_APS(6200));//6200
            DJIMotorSetRef(friction_r, FRICTION_RPM_2_APS(6200));
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    // 调试镜像更新
    dbg_shoot_mode = (float)shoot_cmd_recv.shoot_mode;
    dbg_friction_mode = (float)shoot_cmd_recv.friction_mode;
    dbg_load_mode = (float)shoot_cmd_recv.load_mode;
    dbg_bullet_speed = (float)shoot_cmd_recv.bullet_speed;
    dbg_shoot_rate = shoot_cmd_recv.shoot_rate;
    dbg_friction_ref = friction_l->motor_controller.pid_ref;
    dbg_friction_l_speed = friction_l->measure.speed_aps;
    dbg_friction_r_speed = friction_r->measure.speed_aps;
    dbg_friction_output = friction_l->motor_controller.speed_PID.Output;
    dbg_friction_stop = (float)friction_l->stop_flag;
    dbg_loader_ref = loader->motor_controller.pid_ref;
    dbg_loader_speed = loader->measure.speed_aps;
    dbg_loader_total_angle = loader->measure.total_angle;
    dbg_loader_output = loader->motor_controller.speed_PID.Output;
    dbg_loader_stop = (float)loader->stop_flag;

    // PID参数写回:EmberProbe修改镜像值后,下一控制周期生效
    friction_l->motor_controller.speed_PID.Kp = dbg_friction_speed_kp;
    friction_l->motor_controller.speed_PID.Ki = dbg_friction_speed_ki;
    friction_l->motor_controller.speed_PID.Kd = dbg_friction_speed_kd;
    friction_l->motor_controller.speed_PID.MaxOut = dbg_friction_speed_maxout;
    friction_l->motor_controller.speed_PID.IntegralLimit = dbg_friction_speed_ilim;
    loader->motor_controller.speed_PID.Kp = dbg_loader_speed_kp;
    loader->motor_controller.speed_PID.Ki = dbg_loader_speed_ki;
    loader->motor_controller.speed_PID.Kd = dbg_loader_speed_kd;
    loader->motor_controller.speed_PID.MaxOut = dbg_loader_speed_maxout;
    loader->motor_controller.speed_PID.IntegralLimit = dbg_loader_speed_ilim;
    loader->motor_controller.angle_PID.Kp = dbg_loader_angle_kp;
    loader->motor_controller.angle_PID.Ki = dbg_loader_angle_ki;
    loader->motor_controller.angle_PID.Kd = dbg_loader_angle_kd;
    loader->motor_controller.angle_PID.MaxOut = dbg_loader_angle_maxout;

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}