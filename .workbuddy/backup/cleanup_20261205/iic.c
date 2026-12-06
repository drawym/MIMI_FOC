/**
  ******************************************************************************
  * @file    iic.c
  * @brief   I2C 总线驱动实现（GPIO 模拟时序）
  *
  *  为什么用开漏 + 上拉：
  *      I2C 是"线与"总线，任何设备都能把 SDA 拉低，靠上拉电阻恢复高电平。
  *      GPIO 配成开漏后，写 1 = 释放总线（由上拉拉高），写 0 = 主动拉低，
  *      这样主机读 ACK 时不会和从机的下拉冲突。
  *      同时开漏模式下输入通路仍然有效，可以直接读引脚电平。
  *
  *  时序要点（每个 bit 都在 SCL 高电平期间稳定）：
  *      起始：SCL 高时 SDA 由高变低
  *      数据：SCL 低时改变 SDA，SCL 高时采样
  *      停止：SCL 高时 SDA 由低变高
  ******************************************************************************
  */

#include "iic.h"

#if (IIC_USE_HARDWARE == 0)

/* ---- 引脚操作：开漏输出下，写 1 等于释放总线 ---- */
#define SCL_HIGH()    gpio_bits_set(IIC_GPIO, IIC_SCL_PIN)
#define SCL_LOW()     gpio_bits_reset(IIC_GPIO, IIC_SCL_PIN)
#define SDA_HIGH()    gpio_bits_set(IIC_GPIO, IIC_SDA_PIN)
#define SDA_LOW()     gpio_bits_reset(IIC_GPIO, IIC_SDA_PIN)
#define SDA_READ()    (gpio_input_data_bit_read(IIC_GPIO, IIC_SDA_PIN) != RESET)

/**
  * @brief  半周期延时（约 0.9us，对应 400kHz）
  */
static void iic_delay(void)
{
  volatile uint32_t loop = IIC_DELAY_LOOPS;

  while (loop--)
  {
  }
}

/**
  * @brief  起始信号：SCL 保持高时，SDA 由高变低
  */
static void iic_start(void)
{
  SDA_HIGH();
  SCL_HIGH();
  iic_delay();
  SDA_LOW();      /* 这一下降沿就是起始条件 */
  iic_delay();
  SCL_LOW();      /* 拉低 SCL，准备发送第一个 bit */
}

/**
  * @brief  停止信号：SCL 保持高时，SDA 由低变高
  */
static void iic_stop(void)
{
  SDA_LOW();
  iic_delay();
  SCL_HIGH();
  iic_delay();
  SDA_HIGH();     /* 这一上升沿就是停止条件 */
  iic_delay();
}

/**
  * @brief  发送 1 字节并读从机应答
  * @param  data 要发送的字节（高位先出）
  * @retval 0=从机应答(ACK)；1=无应答(NACK)
  */
static uint8_t iic_write_byte(uint8_t data)
{
  uint8_t bit;
  uint8_t nack;

  for (bit = 0U; bit < 8U; bit++)
  {
    if (data & 0x80U)
    {
      SDA_HIGH();
    }
    else
    {
      SDA_LOW();
    }
    data <<= 1;

    iic_delay();
    SCL_HIGH();     /* SCL 高电平期间数据必须稳定 */
    iic_delay();
    SCL_LOW();
  }

  /* 第 9 个时钟：主机释放 SDA，让从机拉低表示应答 */
  SDA_HIGH();
  iic_delay();
  SCL_HIGH();
  iic_delay();
  nack = SDA_READ() ? 1U : 0U;   /* 读到高电平说明没人应答 */
  SCL_LOW();
  iic_delay();

  return nack;
}

/**
  * @brief  读 1 字节并给出主机应答
  * @param  send_ack 1=回 ACK（还要继续读）；0=回 NACK（这是最后一个字节）
  * @retval 读到的字节
  */
static uint8_t iic_read_byte(uint8_t send_ack)
{
  uint8_t bit;
  uint8_t data = 0U;

  SDA_HIGH();     /* 释放 SDA，交给从机驱动 */

  for (bit = 0U; bit < 8U; bit++)
  {
    iic_delay();
    SCL_HIGH();
    iic_delay();

    data <<= 1;
    if (SDA_READ())
    {
      data |= 1U;
    }

    SCL_LOW();
  }

  /* 第 9 个时钟：主机应答。继续读回 ACK，最后一字节回 NACK */
  if (send_ack)
  {
    SDA_LOW();
  }
  else
  {
    SDA_HIGH();
  }
  iic_delay();
  SCL_HIGH();
  iic_delay();
  SCL_LOW();
  SDA_HIGH();     /* 释放总线 */
  iic_delay();

  return data;
}

void iic_init(void)
{
  gpio_init_type gpio_struct;

  crm_periph_clock_enable(IIC_GPIO_CLOCK, TRUE);

  gpio_default_para_init(&gpio_struct);
  gpio_struct.gpio_pins = IIC_SCL_PIN | IIC_SDA_PIN;
  gpio_struct.gpio_mode = GPIO_MODE_OUTPUT;
  gpio_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;   /* 开漏，配合上拉实现线与 */
  gpio_struct.gpio_pull = GPIO_PULL_UP;                 /* 内部上拉兜底，外部有 4.7k 更好 */
  gpio_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
  gpio_init(IIC_GPIO, &gpio_struct);

  /* 总线回到空闲态：SCL、SDA 都释放为高 */
  SCL_HIGH();
  SDA_HIGH();
}

uint8_t iic_write_reg8(uint8_t dev_addr, uint8_t reg, uint8_t value)
{
  iic_start();

  if (iic_write_byte((uint8_t)(dev_addr << 1)))          /* 设备地址 + 写 */
  {
    iic_stop();
    return 1U;
  }
  if (iic_write_byte(reg))                               /* 寄存器地址 */
  {
    iic_stop();
    return 1U;
  }
  if (iic_write_byte(value))                             /* 数据 */
  {
    iic_stop();
    return 1U;
  }

  iic_stop();
  return 0U;
}

uint8_t iic_read_regs8(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  uint16_t index;

  if ((buf == 0) || (len == 0U))
  {
    return 1U;
  }

  /* ---- 第一阶段：写寄存器地址 ---- */
  iic_start();
  if (iic_write_byte((uint8_t)(dev_addr << 1)))
  {
    iic_stop();
    return 1U;
  }
  if (iic_write_byte(reg))
  {
    iic_stop();
    return 1U;
  }

  /* ---- 第二阶段：重复起始，切换成读 ---- */
  iic_start();
  if (iic_write_byte((uint8_t)((dev_addr << 1) | 0x01U)))
  {
    iic_stop();
    return 1U;
  }

  for (index = 0U; index < len; index++)
  {
    /* 只有最后一个字节回 NACK，告诉从机"到此为止" */
    buf[index] = iic_read_byte(((index + 1U) < len) ? 1U : 0U);
  }

  iic_stop();
  return 0U;
}

#else /* IIC_USE_HARDWARE != 0 */

/* ---------------------------------------------------------------------------
 * 硬件 I2C 分支：当前工程用 PA0/PA1，不具备 I2C 复用，不会走这里。
 * 将来若改接到 PB6/PB7（或 PB8/PB9），把 iic.h 的 IIC_PIN_GROUP 改成
 * 对应组、IIC_USE_HARDWARE 置 1，再补 i2c_init + 收发实现。
 * 保留这个 #error 是为了防止"以为切了硬件、其实是空实现"。
 * ------------------------------------------------------------------------- */
#error "硬件 I2C 分支尚未实现，请先把 IIC_USE_HARDWARE 设回 0（软件模拟）"

#endif /* IIC_USE_HARDWARE */
