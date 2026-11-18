#include "ma600.h"
#include "bsp_dwt.h"
#include "memory.h"
#include "stdlib.h"

/* 按注册顺序的实例登记表,供MA600ReadReg/MA600WriteReg按idx访问(顺序与ma600_task注册顺序一致) */
static MA600Instance *ma600_registry[MA600_REG_CNT_MAX];
static uint8_t ma600_registry_cnt = 0;

/**
 * @brief 解析rx_buffer中的角度数据并更新实例
 * @note  MA600流式协议: CS拉低后第一个16bit(即rx_buffer[0]:[1], 大端序)就是角度,
 *        同一CS内若继续读取,第二个16bit是多圈/速度计数而非角度
 */
static void MA600Decode(MA600Instance *ma600)
{
    ma600->raw_angle = ((uint16_t)ma600->rx_buffer[0] << 8) | ma600->rx_buffer[1];
    ma600->angle_rad = (float)ma600->raw_angle / 65536.f * PI2 - ma600->zero_offset_rad;
    // 限幅到0~2π
    while (ma600->angle_rad < 0.f)
        ma600->angle_rad += PI2;
    while (ma600->angle_rad >= PI2)
        ma600->angle_rad -= PI2;
    ma600->angle_deg = ma600->angle_rad * 57.29578f;
}

/**
 * @brief 读取完成钩子的空实现,上层可用同名函数覆盖(见ma600_task.c的链式读取)
 * @note  这里必须保留__weak,否则上层不覆盖时链接会报未定义
 */
__weak void MA600SampleDone(MA600Instance *ma600)
{
    (void)ma600;
}

/**
 * @brief SPI传输完成回调,仅工作在IT/DMA模式下被bsp层调用,通过id找回实例并解析数据
 */
static void MA600SPICallback(SPIInstance *spi_ins)
{
    MA600Instance *ma600 = (MA600Instance *)spi_ins->id;
    MA600Decode(ma600);
    MA600SampleDone(ma600); // 链式读取:在此发起下一路(空实现时什么也不做)
}

MA600Instance *MA600Register(MA600_Init_Config_s *config)
{
    MA600Instance *ma600 = (MA600Instance *)malloc(sizeof(MA600Instance));
    memset(ma600, 0, sizeof(MA600Instance));

    ma600->zero_offset_rad = config->zero_offset_rad;

    // MA600流式协议读取角度无需发寄存器地址, 发送内容不影响MISO输出, 填0即可
    ma600->tx_buffer[0] = 0x00u;
    ma600->tx_buffer[1] = 0x00u;

    // 填充SPI配置并注册,id指向ma600实例,传输完成回调中通过id找回实例(父指针)
    SPI_Init_Config_s spi_config = {
        .spi_handle = config->spi_handle,
        .GPIOx = config->cs_gpiox,
        .cs_pin = config->cs_pin,
        .spi_work_mode = config->spi_work_mode,
        .callback = MA600SPICallback,
        .id = ma600,
    };
    ma600->spi_ins = SPIRegister(&spi_config);

    // 登记到注册表,供MA600ReadReg/MA600WriteReg按idx访问
    if (ma600_registry_cnt < MA600_REG_CNT_MAX)
        ma600_registry[ma600_registry_cnt++] = ma600;

    return ma600;
}

void MA600Update(MA600Instance *ma600)
{
    // CS拉低期间MISO流式移出角度, 2字节收发即可; 阻塞模式传输完成后立即解析
    SPITransRecv(ma600->spi_ins, ma600->rx_buffer, ma600->tx_buffer, MA600_SPI_BUFF_SIZE);
    // 阻塞模式不会触发回调,传输完成后直接解析; IT/DMA模式在回调中解析
    if (ma600->spi_ins->spi_work_mode == SPI_BLOCK_MODE)
        MA600Decode(ma600);
}

/* ---------------- 寄存器访问(SPI,手册Figure 14/15 & Table 5) ----------------
 * ★★ 每个16bit帧都是独立的CS事务:一帧结束必须把CS拉高,帧间留 tIDLE_COMMAND≥120ns
 *    (手册Table 3),下一帧再重新拉低CS。
 *    若把多帧塞进同一个CS低电平(一次传4/6字节),传感器看到的是连续32/48个时钟,
 *    会按Figure 13的"32bit读角度+多圈"来解析,寄存器值根本不会被送出,表现为
 *    回读恒为0(甚至连写命令都没被识别,写入不生效)。
 */

/* 调参观测:寄存器访问的中间结果(排查用,问题定位后可删)
 * dbg_ma600_reg_rx[6] 是"最近一次事务"的原始字节快照,布局:
 *   读: [0]=响应帧Angle[15:8] [1]=响应帧寄存器值 [2]=命令帧Angle[15:8] [3]=命令帧Angle[7:0] [4][5]=未用
 *   写: [0]=帧3 Angle[15:8] [1]=帧3 回读值 [2][3]=帧1(0xEA54)回值 [4][5]=帧2(地址+值)回值
 * 单帧/单轮的更清晰对照用下面的按轮数组 */
uint8_t dbg_ma600_reg_hal_status;
uint8_t dbg_ma600_reg_rx[6];
uint16_t dbg_ma600_reg_calls;
/* 读寄存器时"命令帧"(帧1)在CIPO上返回的16bit,正常应≈该路流式读的raw_angle;
 * 若它≈raw_angle 说明命令帧被正常服务,问题在响应帧;若它为0 说明命令帧根本没被读出来 */
uint16_t dbg_ma600_cmd_angle[MA600_REG_CNT_MAX];
/* 响应帧的寄存器值(按轮),等价于MA600ReadReg的返回值,便于和cmd_angle并排看 */
uint8_t dbg_ma600_resp_val[MA600_REG_CNT_MAX];

/* 帧间CS高电平时间(us),可在线watch调整:
 * 手册tIDLE_COMMAND最小只有120ns,但实测给~1us时传感器似乎没把CS上升沿当成帧边界
 * (命令帧仍正常回角度,而响应帧恒回0x0000,形同"32时钟读角度+多圈"的第二字),
 * 所以这里默认放宽到200us,并做成可调变量,便于用EmberProbe从1us扫到500us观察响应帧变化 */
float dbg_ma600_frame_gap_us = 200.0f;

static void MA600FrameGap(void)
{
    DWT_Delay(dbg_ma600_frame_gap_us * 0.000001f); // DWT_Delay单位为秒,且关中断时可用
}

/**
 * @brief 发送一个16bit帧,独占一次CS低电平(帧边界由CS上升沿界定)
 * @param frame 该帧要发出的16bit内容(MSB先出)
 * @param rx2   本帧CIPO返回的16bit;传NULL表示不关心
 * @note  帧前先保证CS已经为高并保持tIDLE_COMMAND,再拉低CS开始新帧
 */
static void MA600XferFrame(SPIInstance *spi, uint16_t frame, uint8_t *rx2)
{
    uint8_t tx[2] = {(uint8_t)(frame >> 8), (uint8_t)(frame & 0xFFu)};
    uint8_t rx[2] = {0, 0};
    MA600FrameGap(); // 与上一帧之间CS必须为高并保持≥tIDLE_COMMAND
    HAL_GPIO_WritePin(spi->GPIOx, spi->cs_pin, GPIO_PIN_RESET);
    dbg_ma600_reg_hal_status = (uint8_t)HAL_SPI_TransmitReceive(spi->spi_handle, tx, rx, 2, 1000);
    HAL_GPIO_WritePin(spi->GPIOx, spi->cs_pin, GPIO_PIN_SET);
    if (rx2 != NULL)
    {
        rx2[0] = rx[0];
        rx2[1] = rx[1];
    }
}

uint8_t MA600ReadReg(uint8_t idx, uint8_t addr)
{
    if (idx >= ma600_registry_cnt)
        return 0;
    SPIInstance *spi = ma600_registry[idx]->spi_ins;
    uint8_t rx_cmd[2] = {0, 0};
    uint8_t rx_resp[2] = {0, 0};
    // 帧1: 0xD2+地址, CIPO回16bit角度(命令是否被正常服务,就看这里)
    MA600XferFrame(spi, (uint16_t)(((uint16_t)MA600_SPI_CMD_READ_REG << 8) | addr), rx_cmd);
    // 帧2: 0x0000, CIPO回 Angle[15:8] + 寄存器值
    MA600XferFrame(spi, 0x0000u, rx_resp);

    uint16_t cmd_angle = ((uint16_t)rx_cmd[0] << 8) | rx_cmd[1];
    dbg_ma600_cmd_angle[idx] = cmd_angle;
    dbg_ma600_resp_val[idx] = rx_resp[1];
    dbg_ma600_reg_rx[0] = rx_resp[0]; // 响应帧 Angle[15:8]
    dbg_ma600_reg_rx[1] = rx_resp[1]; // 响应帧 寄存器值
    dbg_ma600_reg_rx[2] = rx_cmd[0];  // 命令帧 Angle[15:8]
    dbg_ma600_reg_rx[3] = rx_cmd[1];  // 命令帧 Angle[7:0]
    return rx_resp[1];
}

uint8_t MA600WriteReg(uint8_t idx, uint8_t addr, uint8_t value)
{
    if (idx >= ma600_registry_cnt)
        return 0;
    SPIInstance *spi = ma600_registry[idx]->spi_ins;
    uint8_t rx_cmd[2] = {0, 0};
    uint8_t rx_dat[2] = {0, 0};
    uint8_t rx_resp[2] = {0, 0};
    // 帧1: 写命令 0xEA54
    MA600XferFrame(spi, MA600_SPI_CMD_WRITE_REG, rx_cmd);
    // 帧2: 地址 + 值(手册:该帧CIPO为undefined data,也存下来看)
    MA600XferFrame(spi, (uint16_t)(((uint16_t)addr << 8) | value), rx_dat);
    // 帧3: 0x0000, CIPO回 Angle[15:8] + 新写入值(回读校验)
    MA600XferFrame(spi, 0x0000u, rx_resp);

    dbg_ma600_resp_val[idx] = rx_resp[1];
    dbg_ma600_reg_rx[0] = rx_resp[0];
    dbg_ma600_reg_rx[1] = rx_resp[1];
    dbg_ma600_reg_rx[2] = rx_cmd[0];
    dbg_ma600_reg_rx[3] = rx_cmd[1];
    dbg_ma600_reg_rx[4] = rx_dat[0];
    dbg_ma600_reg_rx[5] = rx_dat[1];
    return rx_resp[1];
}