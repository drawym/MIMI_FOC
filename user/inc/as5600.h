/**
  ******************************************************************************
  * @file    as5600.h
  * @brief   AS5600 磁编码器驱动（I2C 接口，12 位绝对角度）
  *
  *  器件要点：
  *      - I2C 地址 0x36（7 位），支持 400kHz
  *      - 输出单圈绝对角度 0~4095，对应 0~360°
  *      - 没有多圈计数寄存器，圈数只能靠软件在角度回绕时累计
  *      - 实测本电机的芯片是 AS5600 兼容型号，状态位不可靠，不读状态寄存器
  *
  *  用法：
  *      as5600_init();                       // 上电调一次
  *      循环里 as5600_update();              // 周期调用（建议 10ms），自动算速度
  *      然后随时取：
  *          as5600_get_angle_raw()           当前角度码值（做 FOC 用这个）
  *          as5600_get_angle_deg()           当前角度（度）
  *          as5600_get_speed_rpm()           当前机械转速
  *          as5600_get_turn_count()          累计圈数
  *
  *  ⚠ 采样周期的约束：
  *      单圈绝对角度只有 0~4095，两次采样之间如果转过超过半圈，就分不清
  *      是正转半圈还是反转半圈（回绕歧义）。所以 update 的周期必须满足
  *         转速(rpm) × 周期(s) < 30
  *      10ms 周期下最高可测 3000rpm，够用。
  ******************************************************************************
  */

#ifndef AS5600_H
#define AS5600_H

#include "at32f435_437.h"

/* ---- 器件参数 ---- */
#define AS5600_I2C_ADDR        0x36U    /* 7 位地址（不含读写位） */
#define AS5600_RESOLUTION      4096.0f  /* 12 位 = 每圈 4096 个码 */

/* ---- 用于 FOC 的换相参数（换电机/改接线只动这三个宏）---- */
#define AS5600_POLE_PAIRS      7        /* 极对数（12N14P = 7 对） */
#define AS5600_ELEC_OFFSET     0.0f     /* 电角度零偏（rad），上板标定后填这里 */
#define AS5600_ELEC_DIR        1.0f     /* 方向：1=编码器与相序同向，-1=反向 */

/* 速度分频：update() 每调用 10 次算一次速度（1ms 调用 -> 10ms 测速） */
#define AS5600_SPEED_DECIM     10U

/* ---- 寄存器地址（驱动只读原始角度，其他寄存器状态位不可靠不用） ---- */
#define AS5600_REG_RAW_ANGLE   0x0CU    /* 原始角度高字节，0x0D 是低字节 */

/**
  * @brief  初始化编码器：初始化 I2C 总线、复位内部状态
  */
void as5600_init(void);

/**
  * @brief  周期更新：读角度 + 算速度 + 累计圈数
  * @note   建议 1ms 调用一次（角度要新鲜，FOC 换相用）；速度内部 10 分频，
  *         即每 10 次（10ms）算一次，兼顾噪声与响应。
  */
void as5600_update(void);

/**
  * @brief  取 FOC 用电角度（0~2pi rad）
  * @note   = 码值/4096 x 2pi x 极对数 x 方向 + 零偏；直接喂模型 Encoder_Theta
  */
float as5600_get_theta_e(void);

/**
  * @brief  取"原生"电角度：不带零偏、方向固定 +1
  * @note   只给零偏标定算法用（标定时会同时试 ±1 两种方向，取相关性高的）
  */
float as5600_get_theta_e_raw(void);

/**
  * @brief  设置/读取电角度零偏（rad），用于运行时标定
  * @note   编码器零点与转子磁极零点不一定重合；零偏错 90° 的表现就是
  *         "电流很大、电机不转、有啸叫"。
  */
void  as5600_set_elec_offset(float offset_rad);
float as5600_get_elec_offset(void);

/**
  * @brief  设置/读取电角度方向（+1 或 -1）
  * @note   编码器计数方向与相序相反时设为 -1；速度会同步取反。
  */
void  as5600_set_elec_dir(float dir);
float as5600_get_elec_dir(void);

/**
  * @brief  取最近一次更新的角度码值（0~4095）
  * @note   做有感 FOC 的电角度换算用这个，比 deg 少一次浮点乘除。
  */
uint16_t as5600_get_angle_raw(void);

/**
  * @brief  取当前角度（0~360 度）
  */
float as5600_get_angle_deg(void);

/**
  * @brief  取当前机械转速
  * @retval rpm，正=角度递增方向，负=反向
  */
float as5600_get_speed_rpm(void);

/**
  * @brief  取累计圈数（正反转都累计，向下取整）
  * @retval 圈数，可为负
  */
int32_t as5600_get_turn_count(void);

#endif /* AS5600_H */
