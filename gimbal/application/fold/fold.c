#include "fold.h"
#include "robot_def.h"

#include "dmmotor.h"
#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h> // fabsf,上电位姿识别与到位判定用

/* 折叠机构,由一个DM4310电机角度环驱动,在展开/折叠两个位置间切换.
   状态机(本文件):收到FOLD_DOWN(折叠)后依次执行
     IDLE -> CHASSIS_ALIGN(底盘跟随云台到位) -> YAW_PREP(小yaw顶左限位+大yaw到宏指定位置)
     -> FOLD_DOWN(fold电机斜坡折叠) -> FOLDED(保持);
   展开FOLD_UP不经过准备,直接FOLD_UP斜坡到展开位后HOLD_UP释放云台锁定.
   准备与折叠期间云台由robot_cmd按fold_state/fold_yaw_lock覆盖锁定(见FoldCmdOverride),
   fold电机斜坡期间cmd将pitch参考强制为水平值,pitch闭环(IMU反馈)自动跟随补偿,保持云台水平 */
static DMMotorInstance *fold_motor;

static Publisher_t *fold_pub;              // 折叠反馈消息发布者(当前角度+运动中标志+状态机状态)
static Subscriber_t *fold_sub;             // cmd控制消息订阅者
static Fold_Ctrl_Cmd_s fold_cmd_recv;      // 来自cmd的折叠控制信息
static Fold_Upload_Data_s fold_feedback_data; // 发布给cmd的折叠状态

static Subscriber_t *fold_gimbal_sub;      // gimbal_feed订阅者:YAW_PREP到位判定用(小yaw偏角+大yaw位置)
static Gimbal_Upload_Data_s fold_gimbal_feed;

static float fold_ref_now;    // 当前实际下发的角度参考(rad),斜坡轨迹中间值
static uint8_t fold_ref_init; // fold_ref_now是否已用电机当前角度初始化(停机后重新使能需重初始化)
static float fold_last_time;  // dwt定时,计算斜坡dt

// 动态标定的两个位置参考:DM上电读数锚点随上电位姿整体平移约一圈,不能写死,
// 上电首帧反馈时按锚点(FOLD_BOOT_UP/DOWN_POS)识别上电位姿,再叠加行程得到两个目标角
static float fold_ref_up;     // 展开位置参考(rad,动态标定)
static float fold_ref_down;   // 折叠位置参考(rad,动态标定)
static uint8_t fold_ref_cali; // 参考是否已完成标定(收到首帧有效反馈后置1)

static fold_state_e fold_state;  // 状态机当前状态
static uint8_t fold_yaw_lock;    // 云台锁定标志(进入YAW_PREP置1,回IDLE/展开到位清0)
static uint8_t fold_in_progress; // fold电机斜坡运动中标志

// EmberProbe调试镜像结构体定义见fold.h
volatile FoldDbg_s dbg_fold;

void FoldInit()
{
    Motor_Init_Config_s fold_config = {
        .can_init_config = {
            .can_handle = &hcan3,
            .tx_id = 2,
            .rx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 3.0f, // 单角度环:输出直接为力矩指令(N·m)
                .Ki = 0.15,
                .Kd = 0.3,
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
    dbg_fold.kp = fold_motor->angle_PID.Kp;
    dbg_fold.ki = fold_motor->angle_PID.Ki;
    dbg_fold.kd = fold_motor->angle_PID.Kd;
    dbg_fold.mo = fold_motor->angle_PID.MaxOut;
    dbg_fold.il = fold_motor->angle_PID.IntegralLimit;
    dbg_fold.target = 0.0f; // 目标角初值,标定完成后由FoldTask更新

    fold_sub = SubRegister("fold_cmd", sizeof(Fold_Ctrl_Cmd_s));
    fold_pub = PubRegister("fold_feed", sizeof(Fold_Upload_Data_s));
    fold_gimbal_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));

    fold_ref_init = 0; // 首次使能时以电机当前位置作为轨迹起点
    fold_ref_cali = 0; // 上电首帧反馈时标定两个位置参考
    fold_state = FOLD_ST_IDLE;
    fold_yaw_lock = 0;
    fold_in_progress = 0;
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
    SubGetMessage(fold_gimbal_sub, &fold_gimbal_feed);

    FoldRefCalibrate();

    float dt = DWT_GetTimeline_ms() - fold_last_time;
    fold_last_time = DWT_GetTimeline_ms();

    if (!fold_ref_cali) // 参考未标定(反馈异常),强制停机,防止盲动
        fold_cmd_recv.fold_mode = FOLD_OFF;

    FoldStateMachineUpdate();
    FoldMotorControlUpdate(dt);
    FoldFeedbackPublish();
    FoldDebugUpdate();
}

/* 上电首帧反馈标定:两个锚点(-2.08/+2.0)区分度大,比较距离即可识别上电位姿;
 * 展开位上电:展开=锚点,折叠=锚点-行程;折叠位上电:折叠=锚点,展开=锚点+行程;
 * 读数为0说明反馈帧未到(上电瞬间),跳过等下一周期;标定完成前按停机处理 */
void FoldRefCalibrate(void)
{
    if (fold_ref_cali)
        return;
    float p0 = fold_motor->measure.position;
    if (p0 == 0.0f)
        return;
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

/* 折叠状态机状态转移(200Hz):
 * 仅收到折叠(FOLD_DOWN)时走准备流程(底盘跟随→小yaw顶左限位+大yaw到宏位置→折叠),
 * 展开(FOLD_UP)直接执行;任意状态收到FOLD_OFF回IDLE;中途改命令按新目标重新走对应流程 */
void FoldStateMachineUpdate(void)
{
    fold_mode_e cmd = fold_cmd_recv.fold_mode;
    switch (fold_state)
    {
    case FOLD_ST_IDLE:
        if (cmd == FOLD_DOWN)
            fold_state = FOLD_ST_CHASSIS_ALIGN;
        else if (cmd == FOLD_UP)
            fold_state = FOLD_ST_FOLD_UP;
        break;
    case FOLD_ST_CHASSIS_ALIGN:
        if (cmd == FOLD_OFF)
            fold_state = FOLD_ST_IDLE;
        else if (cmd == FOLD_UP)
            fold_state = FOLD_ST_FOLD_UP;
        else if (cmd == FOLD_DOWN && fold_cmd_recv.chassis_aligned)
            fold_state = FOLD_ST_YAW_PREP;
        break;
    case FOLD_ST_YAW_PREP:
        if (cmd == FOLD_OFF)
            fold_state = FOLD_ST_IDLE;
        else if (cmd == FOLD_UP)
            fold_state = FOLD_ST_FOLD_UP;
        else if (cmd == FOLD_DOWN && FoldYawPrepDone())
            fold_state = FOLD_ST_FOLD_DOWN;
        break;
    case FOLD_ST_FOLD_DOWN:
        if (cmd == FOLD_OFF)
            fold_state = FOLD_ST_IDLE;
        else if (cmd == FOLD_UP)
            fold_state = FOLD_ST_FOLD_UP;
        else if (cmd == FOLD_DOWN && fabsf(fold_ref_now - fold_ref_down) < 0.001f)
            fold_state = FOLD_ST_FOLDED;
        break;
    case FOLD_ST_FOLDED:
        if (cmd == FOLD_OFF)
            fold_state = FOLD_ST_IDLE;
        else if (cmd == FOLD_UP)
            fold_state = FOLD_ST_FOLD_UP;
        break;
    case FOLD_ST_FOLD_UP:
        if (cmd == FOLD_OFF)
            fold_state = FOLD_ST_IDLE;
        else if (cmd == FOLD_DOWN)
            fold_state = FOLD_ST_CHASSIS_ALIGN;
        else if (cmd == FOLD_UP && fabsf(fold_ref_now - fold_ref_up) < 0.001f)
            fold_state = FOLD_ST_HOLD_UP;
        break;
    case FOLD_ST_HOLD_UP:
        if (cmd == FOLD_OFF)
            fold_state = FOLD_ST_IDLE;
        else if (cmd == FOLD_DOWN)
            fold_state = FOLD_ST_CHASSIS_ALIGN;
        break;
    default:
        fold_state = FOLD_ST_IDLE;
        break;
    }

    // 云台锁定标志:进入YAW_PREP置位,展开到位/回IDLE清除;
    // FOLD_UP若从FOLDED进入则沿用锁定(展开过程中云台保持折叠姿态),从IDLE进入则不动云台
    if (fold_state == FOLD_ST_YAW_PREP)
        fold_yaw_lock = 1;
    else if (fold_state == FOLD_ST_IDLE || fold_state == FOLD_ST_HOLD_UP)
        fold_yaw_lock = 0;
}

/* 折叠电机输出更新:准备阶段保持在展开位(避免零力下垂),折叠/展开阶段向对应目标匀速斜坡趋近 */
void FoldMotorControlUpdate(float dt)
{
    uint8_t motor_enable = 0;
    float target = fold_ref_up;
    switch (fold_state)
    {
    case FOLD_ST_CHASSIS_ALIGN:
    case FOLD_ST_YAW_PREP: // 准备期间fold电机保持在展开位
        target = fold_ref_up;
        motor_enable = 1;
        break;
    case FOLD_ST_FOLD_DOWN:
    case FOLD_ST_FOLDED:
        target = fold_ref_down;
        motor_enable = 1;
        break;
    case FOLD_ST_FOLD_UP:
    case FOLD_ST_HOLD_UP:
        target = fold_ref_up;
        motor_enable = 1;
        break;
    case FOLD_ST_IDLE:
    default:
        break;
    }

    dbg_fold.target = target;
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
        fold_in_progress = (diff > 0.001f || diff < -0.001f) ? 1 : 0;
    }
    else // 停机:零输入,轨迹状态复位,重新使能后从当前位置继续
    {
        DMMotorStop(fold_motor);
        fold_ref_init = 0;
        fold_in_progress = 0;
    }
}

/* 发布折叠状态,cmd据此覆盖底盘/云台控制、在运动期间强制pitch水平、并据两个目标角判切换方向 */
void FoldFeedbackPublish(void)
{
    fold_feedback_data.fold_angle = (fold_state != FOLD_ST_IDLE) ? fold_ref_now : fold_motor->measure.position;
    fold_feedback_data.fold_up_ref = fold_ref_up;
    fold_feedback_data.fold_down_ref = fold_ref_down;
    fold_feedback_data.fold_in_progress = fold_in_progress;
    fold_feedback_data.fold_state = (uint8_t)fold_state;
    fold_feedback_data.fold_yaw_lock = fold_yaw_lock;
    PubPushMessage(fold_pub, (void *)&fold_feedback_data);
}

/* 更新调试镜像变量(停机时也刷新,便于观察停机过程中的反馈),并写回PID参数:
 * EmberProbe修改镜像值后,下一控制周期生效 */
void FoldDebugUpdate(void)
{
    dbg_fold.ref = fold_ref_now;
    dbg_fold.ang = fold_motor->measure.position;
    dbg_fold.spd = fold_motor->measure.velocity;
    dbg_fold.aout = fold_motor->angle_PID.Output;
    dbg_fold.tq = fold_motor->measure.torque;
    dbg_fold.stop = fold_motor->stop_flag;
    dbg_fold.state = (uint8_t)fold_state;

    fold_motor->angle_PID.Kp = dbg_fold.kp;
    fold_motor->angle_PID.Ki = dbg_fold.ki;
    fold_motor->angle_PID.Kd = dbg_fold.kd;
    fold_motor->angle_PID.MaxOut = dbg_fold.mo;
    fold_motor->angle_PID.IntegralLimit = dbg_fold.il;
}

/* 小yaw左限位相对中位的偏角(rad):符号与gimbal_feedback_data.yaw_small_rel_angle一致(含YAW_BIG_REL2GIMBAL_DIR),
 * 跨编码器0点回绕时先折回±4096再换算,与gimbal.c偏角计算保持同一口径 */
float FoldYawSmallLeftRelRad(void)
{
    int32_t rel_ecd = (int32_t)YAW_SMALL_LIMIT_LEFT_ECD - (int32_t)YAW_SMALL_CENTER_ECD;
    if (rel_ecd > 4096)
        rel_ecd -= 8192;
    else if (rel_ecd < -4096)
        rel_ecd += 8192;
    return YAW_BIG_REL2GIMBAL_DIR * (float)rel_ecd * ECD_ANGLE_COEF_DJI * 0.0174532925f;
}

/* 折叠准备到位判定:小yaw相对偏角到达左限位 且 大yaw位置到达宏指定位置(误差按±π归一,避免多圈差整圈) */
uint8_t FoldYawPrepDone(void)
{
    float big_err = fold_gimbal_feed.yaw_big_pos_rad - FOLD_BIG_YAW_POS_RAD;
    while (big_err > 3.14159265f)
        big_err -= 6.2831853f;
    while (big_err < -3.14159265f)
        big_err += 6.2831853f;
    float small_err = fold_gimbal_feed.yaw_small_rel_angle - FoldYawSmallLeftRelRad();
    return (fabsf(big_err) < FOLD_BIG_YAW_TOL_RAD && fabsf(small_err) < FOLD_YAW_SMALL_LEFT_TOL_RAD) ? 1 : 0;
}
