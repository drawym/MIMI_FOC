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
#define FOC_SPEED_CLOSED_RPM     12.0f

/* 标定提示打印：1=按 KEY1 时打印一行 [CAL] 供人工填零偏；标定完改 0 */
#define FOC_CAL_PRINT            1

/* 清模型状态机、积分器 */
void foc_speed_init(void);

/* 启动：模型内部 Align(0.8s) -> I/f(3.0s, 约12rpm) -> 闭环 */
void foc_speed_start(float target_rpm);

/* 10kHz 调用一次：喂电流 -> 跑模型 -> 写三相 CCR */
void foc_speed_step(int16_t iu_ma, int16_t iv_ma, int16_t iw_ma);

#endif /* FOC_SPEED_H */
