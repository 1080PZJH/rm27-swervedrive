// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include <math.h> // fabsf,折叠方向判断用
#include "dji_motor.h"
#include "bmi088.h"
#include "fold.h" // 折叠状态机小yaw左限位相对偏角计算
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// 私有宏:对齐角由DM4310的position读数(rad)换算成度,与yaw_motor_single_round_angle(0-360°)同量纲
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_RAD * 57.29578f) // 对齐时的角度,0-360,≈-8.96°(输出轴,2026-12-13按offset实测校正)

// pitch/小yaw软件限位已统一放到robot_def.h(云台机构参数集中管理)

// 遥控器摇杆死区,摇杆输出范围±660,低于该值视为回中(0),避免松手后残留小速度导致云台缓慢漂移
#define ROCK_DEADBAND (20.0f)

#define CMD_DT (0.005f)          // cmd任务周期s(200Hz),视觉角速度前馈按此积分到角度参考
#define VISION_DEG2RAD (0.0174532925f)

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static attitude_t *ins_attitude;        // INS姿态数据指针(1kHz刷新),VisionTask用于高频发送

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Publisher_t *fold_cmd_pub;      // 折叠控制消息发布者
static Subscriber_t *fold_feed_sub;    // 折叠反馈信息订阅者
static Fold_Ctrl_Cmd_s fold_cmd_send;  // 传递给折叠机构的控制信息
static Fold_Upload_Data_s fold_fetch_data; // 从折叠机构获取的反馈信息(运动中标志)

static Robot_Status_e robot_state; // 机器人整体工作状态

/* 上电Pitch水平保持标志:上电后为1,期间仅Pitch做IMU水平闭环+重力前馈,两个Yaw零力;
 * 遥控器模式分发给出正常云台模式后清0,急停(拨轮>300/ROBOT_STOP)也清0且不再恢复 */
static uint8_t boot_pitch_hold = 1;

/* 自瞄总开关:遥控器模式拨轮每上推过-100一次翻转一次(边沿触发,无需保持),键鼠模式由G键翻转,
 * 模式切换时清零;开启时摩擦轮同时置位,接管判断统一见VisionAimApply调用处 */
static uint8_t vision_aim_enable = 0;

/* 视觉自瞄接管:由输入分发函数(遥控器摩擦轮开启/键鼠右键)调用,统一覆盖云台参考与开火逻辑 */
static void VisionAimApply()
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 自瞄必须世界系角度闭环
    gimbal_cmd_send.vision_aim = 1; // 通知gimbal当前处于自瞄接管(大yaw归中死区切换为AIM宏)
    // 视觉目标角为绝对参考(云台闭环帧),叠加目标角速度前馈(200Hz积分)跟踪机动目标
    gimbal_cmd_send.yaw_small = vision_recv_data->yaw + vision_recv_data->ref_yaw_v * CMD_DT;
    gimbal_cmd_send.pitch = vision_recv_data->pitch + vision_recv_data->ref_pitch_v * CMD_DT;
    // 视觉目标角速度直通给小yaw速度前馈(替代参考数值微分):干净、无微分噪声与一拍延迟
    gimbal_cmd_send.yaw_small_speed_ff = vision_recv_data->ref_yaw_v;
    // 开火:视觉建议开火→固定射频连发;无建议则停弹(摩擦轮保持)
    if (vision_recv_data->fire_mode == AUTO_FIRE)
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 10; // 视觉建议开火时固定射频,发/秒
    }
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
}

/**
 * @brief 视觉发送数据填充与发送(合并原VisionSetFlag/Altitude/Velocity三个setter调用)
 *        由VisionTask以1kHz调用,挂在INS任务后:姿态/角速度直接取INS解算指针(1kHz新鲜);
 *        颜色/弹速/工作模式取自200Hz RobotCMDTask维护的chassis_fetch_data(裁判数据低频变化)
 */
static void VisionFeedAndSend()
{
    if (ins_attitude == NULL)
        ins_attitude = INS_Init(); // GimbalInit已初始化INS,此处仅获取数据指针,不会重复初始化
    VisionSetFlag(chassis_fetch_data.enemy_color, VISION_MODE_AIM, chassis_fetch_data.bullet_speed);
    // IMU已在INS输出端归一为规范右手系;视觉侧pitch轴相反,按VISION_SEND_IMU_PITCH_SIGN取反后上报
    // 姿态角为度×0.0174533转rad,Gyro为rad/s
    VisionSetAltitude(ins_attitude->YawTotalAngle * VISION_DEG2RAD,
                      ins_attitude->Pitch * VISION_DEG2RAD * VISION_SEND_IMU_PITCH_SIGN,
                      ins_attitude->Roll * VISION_DEG2RAD);
    VisionSetVelocity(ins_attitude->Gyro[2], // 下标[0]=pitch/[1]=roll/[2]=yaw,与gimbal.c一致
                      ins_attitude->Gyro[0] * VISION_SEND_IMU_PITCH_SIGN,
                      ins_attitude->Gyro[1]);
    VisionSend();
}

/**
 * @brief 视觉发送任务,由StartINSTASK以1kHz调用
 *
 */
void VisionTask()
{
    VisionFeedAndSend();
}

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart5);        // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart9);      // 视觉通信:USB CDC Bulk直连talos协议(huart9参数被忽略,保留兼容)

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    fold_cmd_pub = PubRegister("fold_cmd", sizeof(Fold_Ctrl_Cmd_s));
    fold_feed_sub = SubRegister("fold_feed", sizeof(Fold_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;
    gimbal_cmd_send.gimbal_mode = GIMBAL_BOOT_PITCH_HOLD; // 上电先仅保持Pitch水平,等待正常云台控制接管
    boot_pitch_hold = 1;
    gimbal_cmd_send.pitch_torque = 0; // DM pitch电机扭矩,默认不叠加
    gimbal_cmd_send.chassis_gz = 0;   // 底盘自旋角速度前馈默认0,非小陀螺模式恒为0
    gimbal_cmd_send.fold_yaw_lock = 0; // 上电不锁定云台
    fold_cmd_send.chassis_aligned = 0;
    fold_cmd_send.fold_mode = FOLD_OFF; // 上电默认零力停机,拨左开关[上]才展开/折叠,不自动动作;
                                        // 目标角由fold.c上电首帧按锚点动态标定,任意姿态上电均可正确判向;
                                        // 注意:上电零力期间机构可能因重力/pitch反作用矩下垂,建议展开位(有机械限位)上电

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *        云台总指向偏角=大yaw偏角+小yaw相对偏角(二者均为云台逆时针为正),
 *        小陀螺/跟随模式下底盘速度坐标映射与跟随环都以总偏角为准
 */
static void CalcOffsetAngle()
{
    // DM4310倒装:position增大方向为逆时针,与底盘逆时针为正的约定相同,
    // 直接求与对齐角的差并折回±180°即可,云台逆时针转时offset为正
    float diff = (float)gimbal_fetch_data.yaw_motor_single_round_angle - YAW_ALIGN_ANGLE;
    // 叠加小yaw相对偏角(归中环反馈,rad→度),注意取负号:
    // 归中环负反馈稳定要求偏角符号为"枪管沿DM正方向偏为负"(即与大yaw单圈角"position增大方向为正"恒相反,
    // 推导:枪管被小yaw IMU闭环保持不动,φ̇=-ω_载体,收敛要求反馈=-φ),故叠加进offset_angle须取反;
    // 不取反会把跟随误差放大成2倍偏角,小陀螺时vx/vy到底盘系的映射也偏差2倍偏角
    diff -= gimbal_fetch_data.yaw_small_rel_angle * 57.29578f;
    while (diff > 180.0f)
        diff -= 360.0f;
    while (diff < -180.0f)
        diff += 360.0f;
    chassis_cmd_send.offset_angle = diff;
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }
    else if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],小陀螺控制
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }

    // 云台参数,确定云台控制数据
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],视觉模式
    {
        // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
    }
    // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || vision_recv_data->target_state == NO_TARGET)
    {
        // 摇杆速率(rad/s)/200Hz=每周期增量,须与各轴角度环MaxOut匹配
        if ((float)rc_data[TEMP].rc.rocker_l_ > ROCK_DEADBAND || (float)rc_data[TEMP].rc.rocker_l_ < -ROCK_DEADBAND)
            gimbal_cmd_send.yaw_small -= (15.0f / 200.0f) * (float)rc_data[TEMP].rc.rocker_l_ / 660.0f; // 小yaw:满杆15rad/s,与MaxOut一致;规范帧逆时针为正,摇杆右推(正值)=顺时针=yaw减小;大yaw由偏角归中环自动跟随
        if ((float)rc_data[TEMP].rc.rocker_l1 > ROCK_DEADBAND || (float)rc_data[TEMP].rc.rocker_l1 < -ROCK_DEADBAND)
            gimbal_cmd_send.pitch  += (3.0f / 200.0f) * (float)rc_data[TEMP].rc.rocker_l1 / 660.0f;      // pitch:满杆3rad/s,与MaxOut一致
    }
    
    // 云台软件限位已移至RobotCMDTask:用pitch电机position反馈做超限判断(遥控器/键鼠两条路径统一覆盖)
    // 小yaw不再做世界系软限位:大yaw偏角归中环会把相对偏角拉回中位,机械行程由偏角环保证

    // 底盘参数,单位m/s(满杆=MAX_CHASSIS_V_MPS),目前没有加入小陀螺(调试似乎暂时没有必要)
    chassis_cmd_send.vx =  -MAX_CHASSIS_V_MPS * (float)rc_data[TEMP].rc.rocker_r1 / 660.0f; // 右摇杆纵向=前进(x轴),满杆3.5m/s
    chassis_cmd_send.vy =  MAX_CHASSIS_V_MPS * (float)rc_data[TEMP].rc.rocker_r_ / 660.0f; // 右摇杆水平=平移(y轴,向左为正)

    // 发射参数
    // if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
    //     ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
    // else
    //     ; // 弹舱舵机控制,待添加servo_motor模块,关闭

    shoot_cmd_send.shoot_mode = SHOOT_ON; // 遥控器模式下上电即使能发射机构,无需再拨右开关解除;急停仍由EmergencyHandler置OFF覆盖
    shoot_cmd_send.bullet_speed = (Bullet_Speed_e)0; // 遥控器调试模式不指定弹速档:清掉键鼠Z键残留值,走shoot.c默认参考转速(7200rpm),否则命中15/18/30占位case摩擦轮参考被钳为0
    // 拨轮战斗开关(边沿触发):每上推过-100一次翻转一次(开→关→开),无需保持;
    // 开启=摩擦轮+自瞄总开关同时置位,关闭=两者同时断开
    static uint8_t dial_was_up = 0;         // 上一拍拨轮是否处于上推区(<-100)
    uint8_t dial_is_up = (rc_data[TEMP].rc.dial < -100);
    if (dial_is_up && !dial_was_up)         // 上升沿:本拍进入上推区且上一拍不在,仅翻转一次
        vision_aim_enable = !vision_aim_enable;
    dial_was_up = dial_is_up;               // 开关停在-100以下不会连续翻转,回中后才能再次触发
    shoot_cmd_send.friction_mode = vision_aim_enable ? FRICTION_ON : FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -500)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 20;
    // 视觉自瞄:总开关开启(拨轮上推过-100一次)且视觉有有效目标时接管云台与开火;
    // 视觉离线/无解(target_state==NO_TARGET)自动回退纯手动,不影响摩擦轮调试
    if (vision_aim_enable && vision_recv_data->target_state != NO_TARGET)
        VisionAimApply();
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    shoot_cmd_send.shoot_mode = SHOOT_ON; // 键鼠模式下上电即使能发射机构,F键只负责摩擦轮开关,E键负责拨弹;急停仍由EmergencyHandler置OFF覆盖
    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;

    gimbal_cmd_send.yaw_small -= (float)rc_data[TEMP].mouse.x / 660 * 10; // 规范帧逆时针为正,鼠标右移(正值)=顺时针=yaw减小;大yaw由偏角归中环自动跟随
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_V] % 2) // V键切换折叠机构展开/折叠
    {
    case 0:
        fold_cmd_send.fold_mode = FOLD_UP;
        break;
    default:
        fold_cmd_send.fold_mode = FOLD_DOWN;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_G] % 2) // G键翻转自瞄总开关(与摩擦轮F键解耦,可只瞄准不开摩擦轮)
    {
    case 0:
        vision_aim_enable = 0;
        break;
    default:
        vision_aim_enable = 1;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }

    // 视觉自瞄:总开关开启(G键翻转)且视觉有有效目标时接管云台与开火;松开/关闭回手动
    if (vision_aim_enable && vision_recv_data->target_state != NO_TARGET)
        VisionAimApply();
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    static uint8_t rc_lost_logged = 0; // 避免离线期间每周期(200Hz)重复打印

    // 遥控器离线保护:daemon 100ms未收到帧判定离线,期间强制全车零力并断电
    // 离线时rc_data已被RCLostCallback清零,开关读数全为0,不会误触发恢复
    // 恢复策略:重新上线后下一周期由RemoteControlSet/MouseKeySet重新接管,自动恢复运行
    if (!RemoteControlIsOnline())
    {
        if (!rc_lost_logged)
        {
            LOGERROR("[CMD] remote control lost, robot zero force");
            rc_lost_logged = 1;
        }
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.estop = 1; // 额外断电舵向(轮毂由ZERO_FORCE分支断电)
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        fold_cmd_send.fold_mode = FOLD_OFF;
        return; // 离线时无需再判断拨轮急停
    }
    rc_lost_logged = 0;

    // 急停未解除期间(estop仍置位):云台/发射与底盘保持一致,零力停机,
    // 防止RemoteControlSet/MouseKeySet每周期重写gimbal_mode/shoot_mode绕过急停;
    // 直到恢复条件(左开关[中])满足、estop清零后,下一周期才由模式分发函数接管
    if (chassis_cmd_send.estop)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }

    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        boot_pitch_hold = 0; // 急停后不再回到上电Pitch保持
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.estop = 1; // 额外断电舵向(轮毂由ZERO_FORCE分支断电)
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        fold_cmd_send.fold_mode = FOLD_OFF;
        LOGERROR("[CMD] emergency stop!");
    }
    // 左侧开关为[中]恢复正常运行(右开关[上]仅保留小陀螺模式,不再承担急停解除)
    if (switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        robot_state = ROBOT_READY;
        chassis_cmd_send.estop = 0;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/**
 * @brief pitch软件限位:阈值用规范IMU Pitch(dbg_pitch_angle,度,抬头为正)标定,参考与反馈同帧,
 *        直接按[PITCH_LIMIT_DOWN_DEG, PITCH_LIMIT_UP_DEG]钳位;过限时角度环产生回推力矩,反向打杆立即恢复
 */
static void PitchSoftLimit()
{
    LIMIT_MIN_MAX(gimbal_cmd_send.pitch, PITCH_LIMIT_DOWN_DEG * 0.0174532925f, PITCH_LIMIT_UP_DEG * 0.0174532925f);
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    SubGetMessage(fold_feed_sub, &fold_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 底盘跟随到位标志(供fold状态机CHASSIS_ALIGN状态判断)
    fold_cmd_send.chassis_aligned = (fabsf(chassis_cmd_send.offset_angle) < FOLD_CHASSIS_ALIGN_TOL_DEG) ? 1 : 0;
    // 遥控器左侧开关[上]边沿检测(独立于模式分发,每周期执行):每次拨到[上]翻转一次折叠状态(FOLD_UP<->FOLD_DOWN)
    // 上电首周期仅记录开关状态不触发切换:防止遥控器开关恰好停在[上]档位时,上电即自动展开
    static uint8_t switch_left_was_up = 0;
    static uint8_t switch_left_first_cycle = 1;
    uint8_t switch_left_is_up = switch_is_up(rc_data[TEMP].rc.switch_left); // 采样本周期开关档位
    if (switch_left_first_cycle)
    {
        // 上电首周期:只把"上一拍状态"初始化为当前档位并退出,不做切换.
        // 若不判断,开关恰好停在[上]档位上电时,首拍was_up=0会被误判为上升沿,上电即自动展开
        switch_left_was_up = switch_left_is_up;
        switch_left_first_cycle = 0;
    }
    else if (switch_left_is_up && !switch_left_was_up) // 上升沿:本拍[上]且上一拍非[上],仅此一拍成立,开关停在[上]不会连续翻转
    {
        // 准备阶段或折叠运动中再次拨动视为取消/反向展开(fold电机此时仍在展开位,按距离会误判为继续折叠)
        if (fold_fetch_data.fold_state == FOLD_ST_CHASSIS_ALIGN ||
            fold_fetch_data.fold_state == FOLD_ST_YAW_PREP ||
            fold_fetch_data.fold_state == FOLD_ST_FOLD_DOWN)
        {
            fold_cmd_send.fold_mode = FOLD_UP;
        }
        else
        {
            // 方向由电机当前position决定,与上电姿态/历史切换次数无关:离哪个目标近就向另一个目标运动
            // 两个目标角由fold.c上电首帧动态标定(锚点随上电位姿平移约一圈,不能写死),经fold_feed回传
            float fold_pos = fold_fetch_data.fold_angle;
            float dist_up   = fabsf(fold_pos - fold_fetch_data.fold_up_ref);
            float dist_down = fabsf(fold_pos - fold_fetch_data.fold_down_ref);
            fold_cmd_send.fold_mode = (dist_up < dist_down) ? FOLD_DOWN : FOLD_UP;
        }
    }
    switch_left_was_up = switch_left_is_up; // 无条件更新上一拍状态,开关拨回[下]/[中]后才能再次触发边沿

    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    // 模式切换沿:清零自瞄总开关,防止遥控器拨轮残留的使能状态带进键鼠模式
    {
        static uint8_t last_mode = 0; // 0=遥控器,1=键鼠
        uint8_t cur_mode = switch_is_mid(rc_data[TEMP].rc.switch_left) ? 1 : 0; // [中]为键鼠,[下]/[上]均按遥控器处理
        if (cur_mode != last_mode)
            vision_aim_enable = 0;
        last_mode = cur_mode;
    }
    gimbal_cmd_send.vision_aim = 0; // 每周期先清自瞄接管标志,视觉接管时由VisionAimApply置1
    gimbal_cmd_send.yaw_small_speed_ff = 0.0f; // 每周期先清视觉速度前馈,自瞄接管时由VisionAimApply填ref_yaw_v
    float yaw_small_prev = gimbal_cmd_send.yaw_small; // 模式分发前的小yaw参考,折叠锁定期间用于丢弃本周期手动/视觉修改
    // 仅左上开关拨到[下]时取消上电Pitch保持,交由正常遥控控制接管;[中]/[上]保持上电保持
    if (boot_pitch_hold && switch_is_down(rc_data[TEMP].rc.switch_left))
        boot_pitch_hold = 0;
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || switch_is_up(rc_data[TEMP].rc.switch_left)) // [下]遥控器控制;[上]为折叠触发档,保持[上]时同样按遥控器处理(否则折叠完成后摇杆无输入,底盘无法平移)
        RemoteControlSet();
    else if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[中],键鼠控制
        MouseKeySet();

    PitchSoftLimit(); // pitch软限位,遥控器/键鼠两条路径统一覆盖

    AutoMotionUpdate(); // 上电自动运动(宏使能时覆盖yaw/pitch参考,折叠锁定期间自动暂停)

    FoldCmdOverride(yaw_small_prev); // 折叠状态机对底盘/云台控制量的覆盖(须在chassis_gz计算之前)

    // 底盘自旋角速度前馈下发:仅小陀螺模式把底盘IMU实测gz透传给gimbal(大yaw速度参考前馈),
    // 其余模式强制0——跟随模式下若叠加该前馈,大yaw会反向抵消底盘旋转,offset_angle不再变化,底盘跟随环失掉误差来源
    gimbal_cmd_send.chassis_gz = (chassis_cmd_send.chassis_mode == CHASSIS_ROTATE) ? chassis_fetch_data.chassis_gz : 0.0f;

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 上电尚未被正常云台控制接管前(含遥控器离线阶段):仅Pitch水平闭环+重力前馈,两个Yaw零力;
    // 急停分支已把boot_pitch_hold清0,因此不会覆盖急停零力
    if (boot_pitch_hold)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_BOOT_PITCH_HOLD;
        gimbal_cmd_send.pitch = 0.0f;
    }

    // 视觉发送已移至VisionTask(1kHz,由StartINSTASK调度),此处仅维护chassis_fetch_data等低频配置数据

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
    PubPushMessage(fold_cmd_pub, (void *)&fold_cmd_send);
}

/* 折叠状态机对底盘/云台控制量的覆盖(每周期在模式分发与限位之后调用):
 * - CHASSIS_ALIGN:强制底盘跟随云台并对齐,平移置零
 * - 云台锁定(yaw_lock:YAW_PREP/折叠运动/折叠保持):大yaw由gimbal锁到宏位置;
 *   底盘切NO_FOLLOW(大yaw锁位后offset_angle不再随世界指向变化,底盘跟随会持续旋转);
 *   准备/折叠/展开运动期间平移置零,折叠完成保持(FOLDED)后允许手动平移;
 *   屏蔽手动/视觉对小yaw参考的修改;YAW_PREP期间按小yaw相对偏角反馈斜坡推进yaw_small参考顶左限位
 * - 准备与fold运动期间强制pitch参考为水平(0),pitch世界系闭环自动保持水平 */
void FoldCmdOverride(float yaw_small_prev)
{
    uint8_t state = fold_fetch_data.fold_state;
    uint8_t yaw_lock = fold_fetch_data.fold_yaw_lock;

    if (state == FOLD_ST_CHASSIS_ALIGN)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        chassis_cmd_send.vx = 0.0f;
        chassis_cmd_send.vy = 0.0f;
    }
    else if (yaw_lock)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        if (state != FOLD_ST_FOLDED) // 折叠到位保持阶段保留手动平移,其余锁定阶段冻结底盘
        {
            chassis_cmd_send.vx = 0.0f;
            chassis_cmd_send.vy = 0.0f;
        }
    }

    gimbal_cmd_send.fold_yaw_lock = yaw_lock;
    if (yaw_lock)
    {
        gimbal_cmd_send.vision_aim = 0;
        gimbal_cmd_send.yaw_small_speed_ff = 0.0f;
        gimbal_cmd_send.yaw_small = yaw_small_prev; // 丢弃本周期摇杆/鼠标/视觉对小yaw参考的修改
    }
    if (state == FOLD_ST_YAW_PREP)
    {
        // 小yaw相对偏角反馈:目标=左限位相对偏角;yaw_small参考增大→相对偏角减小(朝左限位方向)
        float rel_err = gimbal_fetch_data.yaw_small_rel_angle - FoldYawSmallLeftRelRad();
        float step = FOLD_YAW_SMALL_SPEED_RADPS * CMD_DT;
        if (rel_err > FOLD_YAW_SMALL_LEFT_TOL_RAD)
            gimbal_cmd_send.yaw_small += step;
        else if (rel_err < -FOLD_YAW_SMALL_LEFT_TOL_RAD)
            gimbal_cmd_send.yaw_small -= step;
    }
    // 折叠准备与fold运动过程中强制pitch参考为FOLD_PITCH_DEG(闭环帧rad,规范IMU Pitch,抬头为正),
    // pitch为IMU世界系闭环,参考固定即可让pitch电机自动补偿fold电机转动,保持指定俯仰角
    if (state == FOLD_ST_YAW_PREP || fold_fetch_data.fold_in_progress)
        gimbal_cmd_send.pitch = FOLD_PITCH_DEG * 0.0174532925f;
}

/* 上电自动运动:先pitch后yaw依次在宏设定范围内往返,覆盖手动/视觉参考;
 * 顺序:pitch到上限 → yaw到上限 → pitch到下限 → yaw到下限 → 循环,单轴运动时另一轴保持;
 * AUTO_MOTION_ENABLE=0时为空函数,行为与正常运行完全一致;
 * 折叠锁定/折叠运动期间暂停(内部参考冻结,解锁后继续);急停/遥控器离线仍由EmergencyHandler优先零力 */
void AutoMotionUpdate(void)
{
#if AUTO_MOTION_ENABLE
    if (fold_fetch_data.fold_yaw_lock || fold_fetch_data.fold_in_progress)
        return;

    typedef enum
    {
        AUTO_ST_PITCH_TO_MAX = 0, // pitch向抬头上限运动
        AUTO_ST_YAW_TO_MAX,       // yaw向正向上限运动
        AUTO_ST_PITCH_TO_MIN,     // pitch向低头下限运动
        AUTO_ST_YAW_TO_MIN,       // yaw向负向下限运动,完成后回到pitch上限循环
    } auto_state_e;

    static float auto_yaw_ref = 0.0f, auto_pitch_ref = 0.0f; // 参考(rad),初值对应上电姿态
    static auto_state_e auto_state = AUTO_ST_PITCH_TO_MAX;
    const float yaw_min = AUTO_MOTION_YAW_MIN_DEG * 0.0174532925f;
    const float yaw_max = AUTO_MOTION_YAW_MAX_DEG * 0.0174532925f;
    const float pitch_min = AUTO_MOTION_PITCH_MIN_DEG * 0.0174532925f;
    const float pitch_max = AUTO_MOTION_PITCH_MAX_DEG * 0.0174532925f;
    const float step = AUTO_MOTION_SPEED_RADPS * CMD_DT;

    switch (auto_state)
    {
    case AUTO_ST_PITCH_TO_MAX:
        auto_pitch_ref += step;
        if (auto_pitch_ref >= pitch_max)
        {
            auto_pitch_ref = pitch_max;
            auto_state = AUTO_ST_YAW_TO_MAX;
        }
        break;
    case AUTO_ST_YAW_TO_MAX:
        auto_yaw_ref += step;
        if (auto_yaw_ref >= yaw_max)
        {
            auto_yaw_ref = yaw_max;
            auto_state = AUTO_ST_PITCH_TO_MIN;
        }
        break;
    case AUTO_ST_PITCH_TO_MIN:
        auto_pitch_ref -= step;
        if (auto_pitch_ref <= pitch_min)
        {
            auto_pitch_ref = pitch_min;
            auto_state = AUTO_ST_YAW_TO_MIN;
        }
        break;
    case AUTO_ST_YAW_TO_MIN:
        auto_yaw_ref -= step;
        if (auto_yaw_ref <= yaw_min)
        {
            auto_yaw_ref = yaw_min;
            auto_state = AUTO_ST_PITCH_TO_MAX;
        }
        break;
    default:
        auto_state = AUTO_ST_PITCH_TO_MAX;
        break;
    }

    // 接管云台:世界系角度闭环,清自瞄标志与前馈,丢弃本周期手动/视觉参考
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.yaw_small = auto_yaw_ref;
    gimbal_cmd_send.pitch = auto_pitch_ref;
    gimbal_cmd_send.vision_aim = 0;
    gimbal_cmd_send.yaw_small_speed_ff = 0.0f;
    boot_pitch_hold = 0; // 退出上电Pitch水平保持,否则模式会被覆盖回BOOT_PITCH_HOLD
#endif
}
