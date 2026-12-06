/**
  ******************************************************************************
  * @file    as5600.h
  * @brief   AS5600 磁编码器驱动（I2C，12 位单圈绝对角度）
  ******************************************************************************
  */

#ifndef AS5600_H
#define AS5600_H

#include "at32f435_437.h"

#define AS5600_I2C_ADDR        0x36U    /* 7 位地址 */
#define AS5600_RESOLUTION      4096.0f  /* 每圈码值 */
#define AS5600_REG_RAW_ANGLE   0x0CU    /* 原始角度高字节 */

/* 换电机/改接线只需改这三个宏 */
#define AS5600_POLE_PAIRS      7
#define AS5600_ELEC_OFFSET     0.0f
#define AS5600_ELEC_DIR        1.0f

/* 测速分频：update() 每调用 10 次（10ms）算一次速度 */
#define AS5600_SPEED_DECIM     10U

void    as5600_init(void);
void    as5600_update(void);
void    as5600_speed_reset(void);
float   as5600_get_theta_e(void);
float   as5600_get_theta_e_raw(void);
float   as5600_get_speed_rpm(void);
void    as5600_set_elec_offset(float offset_rad);
void    as5600_set_elec_dir(float dir);

#endif /* AS5600_H */
