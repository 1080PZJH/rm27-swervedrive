#include "fold.h"
#include "robot_def.h"

#include "dmmotor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h> // fabsf,上电位姿识别用

/* 折叠机构,由一个DM4310电机角度环驱动,在展开/折叠两个位置间切换.
   折叠/展开为匀速斜坡轨迹(限速FOLD_SPEED_RADPS),期间cmd将pitch参考强制为水平值,
   pitch闭环(IMU反馈)自动跟随补偿fold转动带来的姿态变化,保持云台水平 */
static DMMotorInstance *fold_motor;

static Publisher_t *fold_pub;              // 折叠反馈消息发布者(当前角度+运动中标志)
static Subscriber_t *fold_sub;             // cmd控制消息订阅者
static Fold_Ctrl_Cmd_s fold_cmd_recv;      // 来自cmd的折叠控制信息
static Fold_Upload_Data_s fold_feedback_data; // 发布给cmd的折叠状态

static float fold_ref_now;   // 当前实际下发的角度参考(rad),斜坡轨迹中间值
static uint8_t fold_ref_init; // fold_ref_now是否已用电机当前角度初始化(停机后重新使能需重初始化)
static float fold_last_time;  // dwt定时,计算斜坡dt

// 动态标定的两个位置参考:DM上电读数锚点随上电位姿整体平移约一圈,不能写死,
// 上电首帧反馈时按锚点(FOLD_BOOT_UP/DOWN_POS)识别上电位姿,再叠加行程得到两个目标角
static float fold_ref_up;     // 展开位置参考(rad,动态标定)
static float fold_ref_down;   // 折叠位置参考(rad,动态标定)
static uint8_t fold_ref_cali; // 参考是否已完成标定(收到首帧有效反馈后置1)

// EmberProbe调试镜像变量:堆指针(fold_motor)无法被采样工具解引用,电机/PID数据镜像到volatile静态变量供在线观察;
// PID参数由FoldTask每周期写回电机,EmberProbe修改镜像后下一周期生效,实现在线调参
static volatile float dbg_fold_target;    // 斜坡轨迹目标角(rad,FOLD_UP/DOWN_ANGLE,停机时保持最后值)
static volatile float dbg_fold_ref_now;   // 当前下发参考(rad,斜坡中间值)
static volatile float dbg_fold_angle;     // 电机position反馈(rad)
static volatile float dbg_fold_speed;     // 电机velocity反馈(rad/s)
static volatile float dbg_fold_angle_out; // 角度环PID输出(=力矩指令,N·m)
static volatile float dbg_fold_torque;    // 电机实际力矩反馈(N·m)
static volatile Motor_Working_Type_e dbg_fold_stop; // 使能状态
static volatile float dbg_fold_angle_kp, dbg_fold_angle_ki, dbg_fold_angle_kd; // 角度环PID增益
static volatile float dbg_fold_angle_maxout, dbg_fold_angle_ilim;              // 角度环输出限幅/积分限幅

void FoldInit()
{
    Motor_Init_Config_s fold_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
            .rx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 6.5f, // 单角度环:输出直接为力矩指令(N·m)
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3,
                .MaxOut = 3, // 力矩限幅(N·m),DM4310最大10
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP, // 单角度环,dmmotor框架下角度环输出直接为力矩
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = DM4310,
    };
    fold_motor = DMMotorInit(&fold_config);

    // PID参数镜像读入初值,此后以镜像为准(FoldTask每周期写回电机实例)
    dbg_fold_angle_kp = fold_motor->angle_PID.Kp;
    dbg_fold_angle_ki = fold_motor->angle_PID.Ki;
    dbg_fold_angle_kd = fold_motor->angle_PID.Kd;
    dbg_fold_angle_maxout = fold_motor->angle_PID.MaxOut;
    dbg_fold_angle_ilim = fold_motor->angle_PID.IntegralLimit;
    dbg_fold_target = 0.0f; // 目标角初值,标定完成后由FoldTask更新

    fold_sub = SubRegister("fold_cmd", sizeof(Fold_Ctrl_Cmd_s));
    fold_pub = PubRegister("fold_feed", sizeof(Fold_Upload_Data_s));

    fold_ref_init = 0; // 首次使能时以电机当前位置作为轨迹起点
    fold_ref_cali = 0; // 上电首帧反馈时标定两个位置参考
    fold_last_time = DWT_GetTimeline_ms();
}

/**
 * @brief 折叠机构任务,随RobotTask以200Hz运行
 *        注意:实测DM上电时以"单圈绝对角"初始化读数,会话内多圈累计,锚点随上电位姿平移约一圈;
 *        上电首帧反馈时按锚点识别上电位姿并动态标定两个位置参考,任意姿态上电均可正确工作,
 *        但零力期间机构可能下垂,标定的是下垂后的位置,建议展开位(机械限位处)上电
 *
 */
void FoldTask()
{
    SubGetMessage(fold_sub, &fold_cmd_recv);

    // 上电首帧反馈标定:两个锚点(-2.08/+2.0)区分度大,比较距离即可识别上电位姿;
    // 展开位上电:展开=锚点,折叠=锚点-行程;折叠位上电:折叠=锚点,展开=锚点+行程
    // 读数为0说明反馈帧未到(上电瞬间),跳过等下一周期;标定完成前按停机处理
    if (!fold_ref_cali)
    {
        float p0 = fold_motor->measure.position;
        if (p0 != 0.0f)
        {
            if (fabsf(p0 - FOLD_BOOT_UP_POS) < fabsf(p0 - FOLD_BOOT_DOWN_POS))
            { // 展开位上电
                fold_ref_up = p0;
                fold_ref_down = p0 - FOLD_TRAVEL_RAD;
            }
            else
            { // 折叠位上电
                fold_ref_down = p0;
                fold_ref_up = p0 + FOLD_TRAVEL_RAD;
            }
            fold_ref_cali = 1;
        }
    }

    float dt = DWT_GetTimeline_ms() - fold_last_time;
    fold_last_time = DWT_GetTimeline_ms();

    float target = 0.0f;
    uint8_t motor_enable = 0;
    if (!fold_ref_cali) // 参考未标定(反馈异常),强制停机,防止盲动
    {
        fold_cmd_recv.fold_mode = FOLD_OFF;
    }
    switch (fold_cmd_recv.fold_mode)
    {
    case FOLD_OFF: // 零输入,停机;轨迹状态复位,重新使能后从当前位置继续
        DMMotorStop(fold_motor);
        fold_ref_init = 0;
        break;
    case FOLD_UP: // 展开
        target = fold_ref_up;
        dbg_fold_target = target;
        motor_enable = 1;
        break;
    case FOLD_DOWN: // 折叠
        target = fold_ref_down;
        dbg_fold_target = target;
        motor_enable = 1;
        break;
    default:
        break;
    }

    if (motor_enable)
    {
        // 轨迹起点:首次使能时取电机当前实际位置,保证从当前位置平滑起步
        if (!fold_ref_init)
        {
            fold_ref_now = fold_motor->measure.position;
            fold_ref_init = 1;
        }

        // 匀速斜坡趋近目标,限速保证pitch闭环来得及补偿,云台保持水平
        float step = FOLD_SPEED_RADPS * dt / 1000.0f;
        float diff = target - fold_ref_now;
        LIMIT_MIN_MAX(diff, -step, step);
        fold_ref_now += diff;

        DMMotorEnable(fold_motor);
        DMMotorSetRef(fold_motor, fold_ref_now);

        // 发布折叠状态,cmd据此在运动期间强制pitch水平、并据两个目标角判切换方向
        fold_feedback_data.fold_angle = fold_ref_now;
        fold_feedback_data.fold_up_ref = fold_ref_up;
        fold_feedback_data.fold_down_ref = fold_ref_down;
        fold_feedback_data.fold_in_progress = (diff > 0.001f || diff < -0.001f);
        PubPushMessage(fold_pub, (void *)&fold_feedback_data);
    }
    else // 停机/无效模式:发布静止状态
    {
        fold_feedback_data.fold_angle = fold_motor->measure.position;
        fold_feedback_data.fold_up_ref = fold_ref_up;
        fold_feedback_data.fold_down_ref = fold_ref_down;
        fold_feedback_data.fold_in_progress = 0;
        PubPushMessage(fold_pub, (void *)&fold_feedback_data);
    }

    // 更新调试镜像变量(停机时也刷新,便于观察停机过程中的反馈)
    dbg_fold_ref_now = fold_ref_now;
    dbg_fold_angle = fold_motor->measure.position;
    dbg_fold_speed = fold_motor->measure.velocity;
    dbg_fold_angle_out = fold_motor->angle_PID.Output;
    dbg_fold_torque = fold_motor->measure.torque;
    dbg_fold_stop = fold_motor->stop_flag;

    // PID参数写回:EmberProbe修改镜像值后,下一控制周期生效
    fold_motor->angle_PID.Kp = dbg_fold_angle_kp;
    fold_motor->angle_PID.Ki = dbg_fold_angle_ki;
    fold_motor->angle_PID.Kd = dbg_fold_angle_kd;
    fold_motor->angle_PID.MaxOut = dbg_fold_angle_maxout;
    fold_motor->angle_PID.IntegralLimit = dbg_fold_angle_ilim;
}
