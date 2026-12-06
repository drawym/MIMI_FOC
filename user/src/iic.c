/**
  ******************************************************************************
  * @file    iic.c
  * @brief   I2C 软件模拟（开漏 + 上拉，约 400kHz）
  ******************************************************************************
  */

#include "iic.h"

#define SCL_HIGH()    gpio_bits_set(IIC_GPIO, IIC_SCL_PIN)
#define SCL_LOW()     gpio_bits_reset(IIC_GPIO, IIC_SCL_PIN)
#define SDA_HIGH()    gpio_bits_set(IIC_GPIO, IIC_SDA_PIN)
#define SDA_LOW()     gpio_bits_reset(IIC_GPIO, IIC_SDA_PIN)
#define SDA_READ()    (gpio_input_data_bit_read(IIC_GPIO, IIC_SDA_PIN) != RESET)

/* 半周期延时，约 0.9us */
static void iic_delay(void)
{
  volatile uint32_t loop = IIC_DELAY_LOOPS;

  while (loop--)
  {
  }
}

/* 起始信号：SCL 高时 SDA 由高变低 */
static void iic_start(void)
{
  SDA_HIGH();
  SCL_HIGH();
  iic_delay();
  SDA_LOW();
  iic_delay();
  SCL_LOW();
}

/* 停止信号：SCL 高时 SDA 由低变高 */
static void iic_stop(void)
{
  SDA_LOW();
  iic_delay();
  SCL_HIGH();
  iic_delay();
  SDA_HIGH();
  iic_delay();
}

/* 发送 1 字节，返回 0=ACK / 1=NACK */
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
    SCL_HIGH();
    iic_delay();
    SCL_LOW();
  }

  SDA_HIGH();
  iic_delay();
  SCL_HIGH();
  iic_delay();
  nack = SDA_READ() ? 1U : 0U;
  SCL_LOW();
  iic_delay();

  return nack;
}

/* 读 1 字节，send_ack: 1=继续读 / 0=最后一字节 */
static uint8_t iic_read_byte(uint8_t send_ack)
{
  uint8_t bit;
  uint8_t data = 0U;

  SDA_HIGH();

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
  SDA_HIGH();
  iic_delay();

  return data;
}

/* 初始化 I2C 总线，回到空闲态 */
void iic_init(void)
{
  gpio_init_type gpio_struct;

  crm_periph_clock_enable(IIC_GPIO_CLOCK, TRUE);

  gpio_default_para_init(&gpio_struct);
  gpio_struct.gpio_pins = IIC_SCL_PIN | IIC_SDA_PIN;
  gpio_struct.gpio_mode = GPIO_MODE_OUTPUT;
  gpio_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
  gpio_struct.gpio_pull = GPIO_PULL_UP;
  gpio_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
  gpio_init(IIC_GPIO, &gpio_struct);

  SCL_HIGH();
  SDA_HIGH();
}

/* 从 7 位地址设备连续读多个寄存器，返回 0=成功 */
uint8_t iic_read_regs8(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  uint16_t index;

  if ((buf == 0) || (len == 0U))
  {
    return 1U;
  }

  /* 先写寄存器地址 */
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

  /* 重复起始，切换为读 */
  iic_start();
  if (iic_write_byte((uint8_t)((dev_addr << 1) | 0x01U)))
  {
    iic_stop();
    return 1U;
  }

  for (index = 0U; index < len; index++)
  {
    buf[index] = iic_read_byte(((index + 1U) < len) ? 1U : 0U);
  }

  iic_stop();
  return 0U;
}
