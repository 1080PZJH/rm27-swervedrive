/**
 * @file    ma600.h
 * @brief   MA600 (MPS MagAlpha, Gen6) 16bit TMR磁编码器SPI驱动
 * @note    MA600的SPI是流式协议: CS拉低后, 每16个时钟MISO直接移出一个16bit角度值
 *          (0~65535对应0~360°), 无需先发寄存器地址; 同一CS内连续第二个16bit是
 *          多圈/速度计数(寄存器0x0001), 不要误当成角度解析(官方Gen6库同此协议,
 *          SPI支持mode1/mode3, 此处用mode3: CPOL=1,CPHA=1)
 */

#ifndef MA600_H
#define MA600_H

#include "bsp_spi.h"
#include "general_def.h"

#define MA600_SPI_BUFF_SIZE 2u  // CS拉低后第一个16bit即角度, 2字节即可完成一次读取

/* 实例登记表容量:MA600ReadReg/WriteReg按注册顺序的idx寻址,上限即同时挂载的最大路数 */
#define MA600_REG_CNT_MAX 8u

/* SPI寄存器访问命令(手册Table 5 & Figure 14/15)
 * 帧边界:一条命令的每个16bit帧都要独立拉低→拉高CS一次,帧间tIDLE_COMMAND≥120ns,
 *         绝不能把多帧拼在一次CS低电平里传(那样会被当成"读角度+多圈"解析) */
#define MA600_SPI_CMD_READ_REG  0xD2u   // 读寄存器: 帧1=0xD2+地址, 帧2=0x0000, 帧2低8位=寄存器值(高8位=角度高字节)
#define MA600_SPI_CMD_WRITE_REG 0xEA54u // 写寄存器: 帧1=0xEA54, 帧2=地址+值, 帧3=0x0000, 帧3低8位=回读值

/* 常用寄存器地址(手册Table 9 Register Map) */
#define MA600_REG_FW   0x0Du    // 数字滤波窗口, 出厂默认5
#define MA600_REG_PRODID 0x1Fu  // 产品版本号, 出厂默认60(0x3C); 常量非0,最适合拿它验证寄存器读是否通
#define MA600_REG_R08  0x08u    // PWMM/PWMF, 出厂默认192(0xC0)
#define MA600_REG_HYS  0x0Cu    // ABZ输出迟滞, 出厂默认16(0x10)
#define MA600_REG_ERR    0x1Au  // 错误标志: bit7=NVMB bit3=ERRCRC bit2=ERRMEM bit1=ERRPAR
#define MA600_ERR_NVMB   0x80u  // NVM忙(NVMB),该窗口内的写命令会被忽略
#define MA600_ERR_ERRMEM 0x04u  // NVM忙时收到SPI写命令(ERRMEM)

typedef struct ma600_instance
{
    SPIInstance *spi_ins;                   // 底层SPI实例
    uint16_t raw_angle;                     // 原始角度值, 0~65535
    float angle_rad;                        // 单圈角度, 已减去零位偏置, 范围0~2π
    float angle_deg;                        // 单圈角度, 范围0~360°
    float zero_offset_rad;                  // 零位偏置, 单位rad
    uint8_t tx_buffer[MA600_SPI_BUFF_SIZE]; // 发送缓冲: 2字节寄存器地址 + 2字节dummy
    uint8_t rx_buffer[MA600_SPI_BUFF_SIZE]; // 接收缓冲: 前2字节为命令阶段无效数据, 后2字节为角度
} MA600Instance;

typedef struct
{
    SPI_HandleTypeDef *spi_handle; // 使用的SPI总线, 如&hspi1
    GPIO_TypeDef *cs_gpiox;        // 片选信号GPIO组, 如GPIOA
    uint16_t cs_pin;               // 片选信号引脚, 如GPIO_PIN_4
    SPI_TXRX_MODE_e spi_work_mode; // SPI工作模式(阻塞/中断/DMA)
    float zero_offset_rad;         // 零位偏置, 单位rad, 读取结果会自动减去该值
} MA600_Init_Config_s;

/**
 * @brief 注册一个MA600编码器实例
 *
 * @param config MA600初始化配置
 * @return MA600Instance* MA600实例指针, 之后通过该指针读取角度
 */
MA600Instance *MA600Register(MA600_Init_Config_s *config);

/**
 * @brief 发起一次角度读取并更新实例中的角度数据
 * @note  阻塞模式: 传输完成后立即解析; IT/DMA模式: 传输完成后在回调中解析,
 *        两种模式下调用此函数后直接读取angle_rad/angle_deg即可
 *
 * @param ma600 MA600实例指针
 */
void MA600Update(MA600Instance *ma600);

/**
 * @brief 一路角度读取完成后的钩子(仅 IT/DMA 模式会被调用)
 * @note  ma600.c 里给了一个空实现(__weak),上层可以在自己的源文件里重写它,
 *        用来做"读完一路立刻发起下一路"的链式读取。阻塞模式不会调用。
 *
 * @param ma600 刚刚完成读取的实例指针
 */
void MA600SampleDone(MA600Instance *ma600);

/**
 * @brief 读一个8bit寄存器(阻塞式,2×16bit帧,每帧独占一次CS)
 * @param idx 实例号(按MA600Register调用顺序,与ma600_task中一致)
 * @param addr 寄存器地址
 * @return 寄存器值,实例号非法时返回0
 */
uint8_t MA600ReadReg(uint8_t idx, uint8_t addr);

/**
 * @brief 写一个8bit寄存器(阻塞式,3×16bit帧,每帧独占一次CS)
 * @note  写的是RAM寄存器,断电丢失;持久化需NVM命令或EVKT工具
 * @return 第三帧回读值,用于校验写入是否生效;实例号非法时返回0
 */
uint8_t MA600WriteReg(uint8_t idx, uint8_t addr, uint8_t value);

/* 调参观测(排查SPI寄存器通信用,问题定位后可删)
 * dbg_ma600_reg_rx[6]: 最近一次事务的原始字节快照
 *   读: [0]=响应帧Angle[15:8] [1]=响应帧寄存器值 [2][3]=命令帧返回的16bit
 *   写: [0]=帧3 Angle[15:8] [1]=帧3回读值 [2][3]=帧1(0xEA54)回值 [4][5]=帧2(地址+值)回值
 */
extern uint8_t dbg_ma600_reg_hal_status;
extern uint8_t dbg_ma600_reg_rx[6];
extern uint16_t dbg_ma600_reg_calls;
/* 按轮:命令帧(帧1)返回的16bit角度,正常应≈该路流式读的raw_angle */
extern uint16_t dbg_ma600_cmd_angle[MA600_REG_CNT_MAX];
/* 按轮:响应帧里的寄存器值(即MA600ReadReg/WriteReg的返回值) */
extern uint8_t dbg_ma600_resp_val[MA600_REG_CNT_MAX];
/* 帧间CS高电平时间(us),可在线改:扫描1~500us观察响应帧是否变化 */
extern float dbg_ma600_frame_gap_us;

#endif // !MA600_H