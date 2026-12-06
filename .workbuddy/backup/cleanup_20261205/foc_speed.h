/**
  ******************************************************************************
  * @file    foc_speed.h
  * @brief   FOC_Model（速度环 + 电流环）硬件胶水层接口
  *
  *  模型代码在 user/foc/FOC_Model.c（Simulink 自动生成，不要手改），
  *  本层负责：单位换算、编码器角度/转速喂入、零位标定、CCR 输出。
  ******************************************************************************
  */

#ifndef FOC_SPEED_H
#define FOC_SPEED_H

#include <stdint.h>

/* 闭环默认目标转速（rpm） */
#define FOC_SPEED_CLOSED_RPM     60.0f

/* 起动阶段（与模型 Chart 的 Motor_state 观测值一致） */
#define FOC_PHASE_IDLE           1U
#define FOC_PHASE_ALIGN          2U
#define FOC_PHASE_IF_RUN         3U
#define FOC_PHASE_CLOSED         4U

/**
  * @brief  初始化：清模型状态机、积分器、标定累计器（电机不转）
  */
void foc_speed_init(void);

/**
  * @brief  启动：置 Motor_OnOff=1，由模型自己走 Align -> I/f -> 闭环
  * @param  target_rpm 闭环后的目标机械转速（rpm）
  * @note   全程 2.0 s：Align 0.3s（锁轴，同时做编码器零位标定）
  *                     + I/f 1.7s（电流闭环、角度开环强拖）
  *                     -> 闭环（角度换编码器、iq 交速度环）
  *         与 Simulink 仿真的起动时序完全一致。
  */
void foc_speed_start(float target_rpm);

/**
  * @brief  停机：输出零矢量由上层负责，本函数只把模型置停机态
  */
void foc_speed_stop(void);

/**
  * @brief  查询当前起动阶段，用于观测/调试
  * @retval 1=IDLE 2=Align 3=I/f 强拖 4=闭环
  */
uint8_t foc_speed_get_state(void);

/**
  * @brief  10kHz 调用一次：喂电流/角度/转速 → 跑模型 → 标定 → 写三相 CCR
  * @param  iu_ma U 相电流（毫安，curr_adc_get_amp 的原始返回值）
  * @param  iv_ma V 相电流（毫安）
  * @param  iw_ma W 相电流（毫安）
  * @note   必须在 ADC 注入完成中断里调用，保证严格 100us 周期：
  *         模型内部靠"数 10 次"产生 1kHz 速度环，周期一乱速度环就乱。
  */
void foc_speed_step(int16_t iu_ma, int16_t iv_ma, int16_t iw_ma);

#endif /* FOC_SPEED_H */
