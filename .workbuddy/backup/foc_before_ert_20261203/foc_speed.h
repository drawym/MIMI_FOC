/**
  ******************************************************************************
  * @file    foc_speed.h
  * @brief   FOC_Model（速度环 + 电流环）硬件胶水层接口
  *
  *  模型代码在 user/foc/FOC_Model.c（Simulink 自动生成，不要手改），
  *  本层负责：单位换算、编码器角度/转速喂入、CCR 输出。
  ******************************************************************************
  */

#ifndef FOC_SPEED_H
#define FOC_SPEED_H

#include <stdint.h>

/* 闭环默认目标转速（rpm）——和 VF 强拖末端速度一致，切换不跳变 */
#define FOC_SPEED_CLOSED_RPM     60.0f

/**
  * @brief  初始化：调用模型 initialize，输入全部清零（电机不转）
  */
void foc_speed_init(void);

/**
  * @brief  启动闭环：清状态机与积分器，置 RunStage，设定目标转速
  * @param  target_rpm 目标机械转速（rpm）
  * @note   有编码器就不需要模型自带的"预定位"，直接进 RunStage，
  *         否则上电会先锁轴约 0.2s。
  */
void foc_speed_start(float target_rpm);

/**
  * @brief  停机：输出零矢量由上层负责，本函数只把模型置停机态
  */
void foc_speed_stop(void);

/**
  * @brief  10kHz 调用一次：喂电流/角度/转速 → 跑模型 → 写三相 CCR
  * @param  iu_ma U 相电流（毫安，curr_adc_get_amp 的原始返回值）
  * @param  iv_ma V 相电流（毫安）
  * @param  iw_ma W 相电流（毫安）
  * @note   必须在 ADC 注入完成中断里调用，保证严格 100us 周期：
  *         模型内部靠"数 10 次"产生 1kHz 速度环，周期一乱速度环就乱。
  */
void foc_speed_step(int16_t iu_ma, int16_t iv_ma, int16_t iw_ma);

#endif /* FOC_SPEED_H */
