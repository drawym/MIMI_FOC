/**
  ******************************************************************************
  * @file    angle_adc.h
  * @brief   模拟量角度反馈：电机模拟输出口（PA0 / ADC2_IN0）
  *
  * 电机每转一圈，模拟输出口给 0~VDD 的线性电压；实测一整圈正好对应
  * ADC 码值 0~4095，因此直接按满量程换算，不做任何上电标定。
  * ADC2 跑 repeat 连续转换，10kHz FOC 中断里只读结果，不做任何轮询。
  ******************************************************************************
  */

#ifndef ANGLE_ADC_H
#define ANGLE_ADC_H

#include "at32f435_437.h"

/* ---------------- 机械与电气参数 ---------------- */
#define ANGLE_POLE_PAIRS        7               /* 极对数：机械角 × Pn = 电角度 */

/* ============================================================================
 * 标定值：只需手工填这两个数（都保留，闭环时要用）
 *   步骤：DIR 先填 +1、OFFSET 先填 0 -> 烧录 -> 按 KEY1
 *         约 0.3s 后串口打印一行 [CAL] thm=xxxmrad | DIR=+1 -> OFFSET=...mrad | DIR=-1 -> OFFSET=...mrad
 *         打印单位是 mrad（毫弧度），填进宏之前要 ÷1000 换成 rad，例如 -1234mrad 填 -1.234f
 *   DIR：ADC 码值增大时，电角度是增大（+1）还是减小（-1）
 *   OFFSET：电角度零偏，单位 rad。DIR=+1 时取 -thm，DIR=-1 时取 +thm，
 *           所以可正可负，范围约 -2π ~ +2π
 * ============================================================================ */
#define ANGLE_ELEC_DIR          1.0f            /* 电角度方向：+1 或 -1 */
#define ANGLE_ELEC_OFFSET_RAD   -5.102f            /* 电角度零偏 rad，可正可负 */

/* ---------------- ADC 量程 ---------------- */
#define ANGLE_ADC_FULL_SCALE    4095.0f         /* 一整圈对应的满量程码值（实测 0~4095） */

/* ---------------- 采样与测速 ---------------- */
#define ANGLE_FOC_DT            (1.0f / 10000.0f)   /* FOC 每拍 100us */
#define ANGLE_SPD_TAPS          10U                 /* 测速窗口：10 个 1ms 样本 = 10ms */
#define ANGLE_SPD_OUT_TICKS     10U                 /* 每 10 拍（1ms）出一个速度 */
#define ANGLE_SPD_LPF           0.30f               /* 转速一阶滤波系数：0~1，1=不滤 */

/* ADC2 使能/校准的等待上限（循环次数），防止初始化死等 */
#define ANGLE_ADC_INIT_WAIT     100000U

void  angle_adc_init(void);
void  angle_adc_step(void);                     /* FOC 中断里调用：读 PA0 并更新角度/转速 */
void  angle_adc_speed_reset(void);              /* 测速基准清零 */

float angle_adc_get_theta_e(void);              /* FOC 用电角度 0~2pi */
float angle_adc_get_theta_e_raw(void);          /* 无零偏/方向的原生电角度，供标定打印 */
float angle_adc_get_speed_rpm(void);            /* 机械转速 rpm（已含方向） */

#endif /* ANGLE_ADC_H */
