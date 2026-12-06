/**
  ******************************************************************************
  * @file    iic.h
  * @brief   I2C 软件模拟驱动（编码器 SCL=PA0 / SDA=PA1）
  ******************************************************************************
  */

#ifndef IIC_H
#define IIC_H

#include "at32f435_437.h"

#define IIC_GPIO            GPIOA
#define IIC_SCL_PIN         GPIO_PINS_0
#define IIC_SDA_PIN         GPIO_PINS_1
#define IIC_GPIO_CLOCK      CRM_GPIOA_PERIPH_CLOCK

#define IIC_DELAY_LOOPS     60U     /* 总线速率约 400kHz，通信不稳可加大 */

void    iic_init(void);
uint8_t iic_read_regs8(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint16_t len);

#endif /* IIC_H */
