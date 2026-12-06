/**
  ******************************************************************************
  * @file    foc_speed.h
  * @brief   FOC_Model（速度环 + 电流环）胶水层接口
  ******************************************************************************
  */

#ifndef FOC_SPEED_H
#define FOC_SPEED_H

#include <stdint.h>

/* 闭环目标机械转速（rpm） */
#define FOC_SPEED_CLOSED_RPM     60.0f

/* 清模型状态机、积分器、标定累计器 */
void foc_speed_init(void);

/* 启动：模型内部 Align(0.3s) -> I/f(1.7s) -> 闭环 */
void foc_speed_start(float target_rpm);

/* 10kHz 调用一次：喂电流 -> 跑模型 -> 标定 -> 写三相 CCR */
void foc_speed_step(int16_t iu_ma, int16_t iv_ma, int16_t iw_ma);

#endif /* FOC_SPEED_H */
