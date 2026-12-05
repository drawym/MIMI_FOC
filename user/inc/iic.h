/**
  ******************************************************************************
  * @file    iic.h
  * @brief   I2C 总线驱动（软件模拟 / 硬件外设二选一，用宏切换）
  *
  *  当前接法（实测确认，2026-11-09 交换扫描定位）：
  *      编码器 SCL -> PA0
  *      编码器 SDA -> PA1
  *    （即两根信号线与屏幕丝印 TP_SDA/TP_SCL 是交叉的，软件里直接按
  *     实际接线定义，不用拆线。如果以后改按丝印接，把两个宏对调回来。）
  *
  *  ⚠ 重要：AT32F435 的 I2C1 只能复用在这几组引脚上
  *        PB6/PB7（默认） 或 PB8/PB9
  *      PA0/PA1 根本没有 I2C 复用功能，因此【只能软件模拟】。
  *      宏做成了编译期检查：一旦把 IIC_USE_HARDWARE 设成 1 而引脚组是 PA01，
  *      直接编译报错，不会让你带着错误配置跑到板子上才发现。
  *
  *  用法：
  *      iic_init();
  *      iic_write_reg8(0x36, 0x0E, 0x00);          // 写单寄存器
  *      iic_read_regs8(0x36, 0x0E, buf, 2);        // 连续读
  ******************************************************************************
  */

#ifndef IIC_H
#define IIC_H

#include "at32f435_437.h"

/*===========================================================================*
 *  一、引脚组选择
 *  改接线时只需要换 IIC_PIN_GROUP 一个宏，下面的引脚定义会自动跟着变
 *===========================================================================*/
#define IIC_PIN_GROUP_PA01    1U   /* PA0=SCL, PA1=SDA —— 无 I2C 复用，只能软件模拟 */
#define IIC_PIN_GROUP_PB67    2U   /* PB6=SCL, PB7=SDA —— I2C1 硬件默认引脚 */
#define IIC_PIN_GROUP_PB89    3U   /* PB8=SCL, PB9=SDA —— I2C1 硬件复用引脚 */

#define IIC_PIN_GROUP         IIC_PIN_GROUP_PA01   /* ← 当前实际接线 */

/*===========================================================================*
 *  二、硬件/软件选择
 *      1 = 用芯片的 I2C 外设（需要引脚组为 PB67 或 PB89）
 *      0 = GPIO 模拟时序（任何引脚都行，当前必须用这个）
 *===========================================================================*/
#define IIC_USE_HARDWARE      0

#if ((IIC_USE_HARDWARE != 0) && (IIC_PIN_GROUP == IIC_PIN_GROUP_PA01))
#error "PA0/PA1 在 AT32F435 上没有 I2C 复用功能，IIC_USE_HARDWARE 必须设为 0（软件模拟）"
#endif

/*===========================================================================*
 *  三、引脚定义（由引脚组自动展开）
 *===========================================================================*/
#if (IIC_PIN_GROUP == IIC_PIN_GROUP_PA01)
  #define IIC_GPIO            GPIOA
  #define IIC_SCL_PIN         GPIO_PINS_0     /* 编码器 SCL 实际接在 PA0 */
  #define IIC_SDA_PIN         GPIO_PINS_1     /* 编码器 SDA 实际接在 PA1 */
  #define IIC_GPIO_CLOCK      CRM_GPIOA_PERIPH_CLOCK
#elif (IIC_PIN_GROUP == IIC_PIN_GROUP_PB67)
  #define IIC_GPIO            GPIOB
  #define IIC_SCL_PIN         GPIO_PINS_6
  #define IIC_SDA_PIN         GPIO_PINS_7
  #define IIC_GPIO_CLOCK      CRM_GPIOB_PERIPH_CLOCK
#elif (IIC_PIN_GROUP == IIC_PIN_GROUP_PB89)
  #define IIC_GPIO            GPIOB
  #define IIC_SCL_PIN         GPIO_PINS_8
  #define IIC_SDA_PIN         GPIO_PINS_9
  #define IIC_GPIO_CLOCK      CRM_GPIOB_PERIPH_CLOCK
#else
  #error "IIC_PIN_GROUP 取值非法"
#endif

/*===========================================================================*
 *  四、时序参数（仅软件模拟用）
 *      一次空循环约 3~4 个时钟 @288MHz，60 次 ≈ 0.9us，
 *      对应 SCL 半周期约 1us -> 总线速率约 400kHz（快速模式上限）
 *      如果通信不稳（长线、无上拉），把这个数加大到 200 可降到 100kHz
 *===========================================================================*/
#define IIC_DELAY_LOOPS       60U

/*===========================================================================*
 *  五、对外接口
 *===========================================================================*/

/**
  * @brief  初始化 I2C 总线（软件模式：开漏输出 + 内部上拉，总线回到空闲态）
  */
void iic_init(void);

/**
  * @brief  向 7 位地址设备的某个 8 位寄存器写 1 字节
  * @param  dev_addr 7 位设备地址（不含读写位，例如 AS5600 是 0x36）
  * @param  reg      寄存器地址
  * @param  value    要写入的值
  * @retval 0=成功；1=设备无应答
  */
uint8_t iic_write_reg8(uint8_t dev_addr, uint8_t reg, uint8_t value);

/**
  * @brief  从 7 位地址设备连续读多个寄存器
  * @param  dev_addr 7 位设备地址
  * @param  reg      起始寄存器地址
  * @param  buf      接收缓冲区
  * @param  len      要读的字节数
  * @retval 0=成功；1=设备无应答
  * @note   自动处理"写地址→重复起始→读数据"的完整时序，
  *         读取多个字节时，最后一个字节回 NACK 再发停止位。
  */
uint8_t iic_read_regs8(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint16_t len);

#endif /* IIC_H */
