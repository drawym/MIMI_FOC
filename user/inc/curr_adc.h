/**
  ******************************************************************************
  * @file    curr_adc.h
  * @brief   三相电流采样（ADC1 注入组，TMR1_CH4 硬件触发）
  ******************************************************************************
  */

#ifndef CURR_ADC_H
#define CURR_ADC_H

#include "at32f435_437.h"

/* 三相序号 */
#define CURR_PHASE_U   0
#define CURR_PHASE_V   1
#define CURR_PHASE_W   2

/* 初始化 ADC1 注入组（PC0/1/2） */
void curr_adc_init(void);

/* 注册"三相数据就绪"回调（ADC 中断内执行） */
void curr_adc_set_done_callback(void (*cb)(void));

/* 零点标定：电机静止时调用，返回 1 成功 / 0 回退标称值 */
uint8_t curr_adc_calibrate(void);

/* 取某相电流（mA，带符号） */
int16_t curr_adc_get_amp(uint8_t phase);

#endif /* CURR_ADC_H */
