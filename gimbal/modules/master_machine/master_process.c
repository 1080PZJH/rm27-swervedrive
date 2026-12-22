/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version talos-protocol
 * @date 2022-11-03
 *
 * USB(VISION_USE_VCP): 对接视觉组talos-master自瞄上位机协议
 *   - 接收: id=0x02完整视觉指令帧(33B), 流式解析(USB逐包≤64B,帧可能跨包/粘包)
 *   - 发送: id=0x01全量IMU帧(37B,每周期) + id=0x03功能开关帧(10Hz)
 * UART(VISION_USE_UART): 保留旧seasky协议路径
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include "general_def.h"

static USARTInstance *vision_usart_instance;

/* 0x03功能开关帧发送分频(1kHz主发送频率下每100周期=10Hz) */
#define VISION_CAP_DIVIDER 100u

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.bullet_speed = bullet_speed;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

void VisionSetVelocity(float yaw_vel, float pitch_vel, float roll_vel)
{
    send_data.yaw_vel = yaw_vel;
    send_data.pitch_vel = pitch_vel;
    send_data.roll_vel = roll_vel;
}

/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 * @attention 由于HAL库的设计问题,串口开启DMA接收之后同时发送有概率出现__HAL_LOCK()导致的死锁,使得无法
 *            进入接收中断.通过daemon判断数据更新,重新调用服务启动函数以解决此问题.
 *
 * @param id vision_usart_instance的地址,此处没用.
 */
static void VisionOfflineCallback(void *id)
{
#ifdef VISION_USE_UART
    USARTServiceInit(vision_usart_instance);
#endif // !VISION_USE_UART
    recv_data.online = 0;                // 标记视觉离线,robot_cmd据此切回手动控制
    recv_data.target_state = NO_TARGET;
    recv_data.fire_mode = NO_FIRE;
    LOGWARNING("[vision] vision offline, restart communication.");
}

#ifdef VISION_USE_UART

/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 */
static void DecodeVision()
{
    uint16_t flag_register;
    DaemonReload(vision_daemon_instance); // 喂狗
    get_protocol_info(vision_usart_instance->recv_buff, &flag_register, (uint8_t *)&recv_data.pitch);
    // TODO: code to resolve flag_register;
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 10,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

/**
 * @brief 发送函数
 *
 */
void VisionSend()
{
    // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
    // 析构后的陷阱需要特别注意!
    static uint16_t flag_register;
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    // TODO: code to set flag_register
    flag_register = 30 << 8 | 0b00000001;
    // 将数据转化为seasky协议的数据包
    get_protocol_send_data(0x02, flag_register, &send_data.yaw, 3, send_buff, &tx_len);
    USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA); // 和视觉通信使用IT,防止和接收使用的DMA冲突
    // 此处为HAL设计的缺陷,DMASTOP会停止发送和接收,导致再也无法进入接收中断.
    // 也可在发送完成中断中重新启动DMA接收,但较为复杂.因此,此处使用IT发送.
    // 若使用了daemon,则也可以使用DMA发送.
}

#endif // VISION_USE_UART

#ifdef VISION_USE_VCP

#include "usbd_cdc_if.h"
#include "bsp_dwt.h"

#define DEG2RAD 0.0174532925f

/* 帧解析状态机状态 */
typedef enum
{
    PARSE_SOF = 0, // 等待帧头0x5A
    PARSE_LEN,     // 等待len
    PARSE_ID,      // 等待id
    PARSE_PAYLOAD, // 接收payload
    PARSE_EOF,     // 等待帧尾0xA5
} ParseState_e;

/* 当前只处理0x02视觉指令帧(33B);未知帧按len丢弃payload即可 */
#define PARSE_MAX_PAYLOAD 29u
#define VISION_CMD_PAYLOAD_LEN 29u

static uint8_t *vision_usb_rx_buff;        // CDC接收缓冲区(CDCInitRxbufferNcallback返回)
static ParseState_e parse_state = PARSE_SOF;
static TalosVisionCmd_s vision_cmd_frame;  // 组包缓冲
static uint8_t parse_idx;                  // payload已接收字节数

/**
 * @brief 帧解析完成处理:0x02帧换算到云台闭环帧写入recv_data
 *        yaw参考闭环帧 = DIR_YAW_SMALL × target_yaw(°) (IMU YawTotalAngle帧,反馈=DIR×原始角)
 *        pitch闭环ref = -IMU原始pitch,视觉target_pitch=-期望原始pitch → ref=DIR_PITCH×(-target_pitch)
 */
static void VisionCmdResolve(void)
{
    DaemonReload(vision_daemon_instance);
    recv_data.online = 1;
    recv_data.distance = vision_cmd_frame.data.distance;
    recv_data.ref_yaw_v = VISION_TARGET_DIR_YAW * GYRO2GIMBAL_DIR_YAW_SMALL * vision_cmd_frame.data.ref_yaw_v * DEG2RAD;
    recv_data.ref_pitch_v = VISION_TARGET_DIR_PITCH * GYRO2GIMBAL_DIR_PITCH * (-vision_cmd_frame.data.ref_pitch_v) * DEG2RAD;
    recv_data.yaw = VISION_TARGET_DIR_YAW * GYRO2GIMBAL_DIR_YAW_SMALL * vision_cmd_frame.data.target_yaw * DEG2RAD;
    recv_data.pitch = VISION_TARGET_DIR_PITCH * GYRO2GIMBAL_DIR_PITCH * (-vision_cmd_frame.data.target_pitch) * DEG2RAD;
    recv_data.fire_mode = vision_cmd_frame.data.fire_advice ? AUTO_FIRE : NO_FIRE;
    /* 无解(距离<0)视为无目标,恢复手动控制;有解即处于收敛瞄准状态 */
    recv_data.target_state =
        (recv_data.distance >= 0.0f) ? TARGET_CONVERGING : NO_TARGET;
}

/**
 * @brief USB接收回调,在USB中断上下文逐包触发(每包≤64B),流式状态机组帧
 * @attention 轻量!不可延时/打印
 */
static void DecodeVision(void)
{
    static uint32_t last_rx_ms = 0;
    uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
    /* USB断线/重枚举可能导致半帧残留(如payload组包中途中断),距上一包超过50ms
       则丢弃残帧状态,从帧头重新同步,避免重连后首帧被污染 */
    if (now_ms - last_rx_ms > 50 && parse_state != PARSE_SOF)
        parse_state = PARSE_SOF;
    last_rx_ms = now_ms;

    for (uint32_t i = 0; i < usb_rx_len; ++i)
    {
        uint8_t byte = vision_usb_rx_buff[i];
        switch (parse_state)
        {
        case PARSE_SOF:
            if (byte == TALOS_SOF)
                parse_state = PARSE_LEN;
            break;
        case PARSE_LEN:
            if (byte == TALOS_SOF) // 连续0x5A视为新帧头
                break;
            if (byte <= PARSE_MAX_PAYLOAD)
            {
                vision_cmd_frame.len = byte;
                parse_state = PARSE_ID;
            }
            else // 超长帧(如Quanta图传)不解析,回退找帧头
                parse_state = PARSE_SOF;
            break;
        case PARSE_ID:
            vision_cmd_frame.id = byte;
            parse_idx = 0;
            parse_state = PARSE_PAYLOAD;
            break;
        case PARSE_PAYLOAD:
            ((uint8_t *)&vision_cmd_frame.data)[parse_idx++] = byte;
            if (parse_idx >= vision_cmd_frame.len)
                parse_state = PARSE_EOF;
            break;
        case PARSE_EOF:
            if (byte == TALOS_EOF &&
                vision_cmd_frame.id == TALOS_ID_VISION_CMD &&
                vision_cmd_frame.len == VISION_CMD_PAYLOAD_LEN)
                VisionCmdResolve();
            parse_state = PARSE_SOF;
            break;
        }
    }
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // USB模式忽略串口参数
    vision_usb_rx_buff = CDCInitRxbufferNcallback(NULL, DecodeVision);

    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback,
        .owner_id = NULL,
        .reload_count = 10, // 100ms无有效帧判定离线
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

/**
 * @brief 发送函数:每周期发送0x01全量IMU帧(1kHz),每100周期发送一次0x03功能开关帧(10Hz)
 * @note  发送缓冲必须为static,USB异步发送期间缓冲内容不能被释放/修改
 */
void VisionSend()
{
    static TalosImuData_s imu_frame;
    static TalosCapData_s cap_frame;
    static uint16_t cap_divider = 0;

    /* 0x01全量IMU帧:姿态为IMU原始帧(rad),视觉以其为云台位姿做解算 */
    imu_frame.sof = TALOS_SOF;
    imu_frame.len = sizeof(imu_frame.data);
    imu_frame.id = TALOS_ID_IMU;
    imu_frame.time_stamp = (uint32_t)DWT_GetTimeline_ms();
    // 敌我颜色换算:robot_def约定enemy_color 0=蓝1=红,talos 0=Red 1=Blue → 自身颜色=敌方颜色值
    imu_frame.data.self_color = (send_data.enemy_color == COLOR_RED) ? 1u : 0u;
    // TODO: 裁判系统实测弹速未接入,暂用弹速档限速值近似下发
    imu_frame.data.bullet_speed = (float)send_data.bullet_speed;
    imu_frame.data.yaw = send_data.yaw;
    imu_frame.data.pitch = send_data.pitch;
    imu_frame.data.roll = send_data.roll;
    imu_frame.data.yaw_vel = send_data.yaw_vel;
    imu_frame.data.pitch_vel = send_data.pitch_vel;
    imu_frame.data.roll_vel = send_data.roll_vel;
    imu_frame.eof = TALOS_EOF;
    CDC_Transmit_HS((uint8_t *)&imu_frame, sizeof(imu_frame)); // 忙/未枚举时内部直接跳过

    /* 0x03功能开关帧 */
    if (++cap_divider >= VISION_CAP_DIVIDER)
    {
        cap_divider = 0;
        cap_frame.sof = TALOS_SOF;
        cap_frame.len = sizeof(cap_frame.data);
        cap_frame.id = TALOS_ID_CAP;
        cap_frame.time_stamp = (uint32_t)DWT_GetTimeline_ms();
        cap_frame.data.following = (send_data.work_mode == VISION_MODE_AIM) ? 1u : 0u;
        cap_frame.data.power_rune = (send_data.work_mode != VISION_MODE_AIM) ? 1u : 0u;
        cap_frame.data.quanta = 0u; // 图传未启用
        cap_frame.eof = TALOS_EOF;
        CDC_Transmit_HS((uint8_t *)&cap_frame, sizeof(cap_frame));
    }
}

#endif // VISION_USE_VCP
