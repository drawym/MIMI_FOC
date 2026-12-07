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
#define ANGLE_ELEC_OFFSET       0.0f            /* 电角度零偏 rad（运行时由 Align 段标定写入） */
#define ANGLE_ELEC_DIR          1.0f            /* 电角度方向 +1/-1（运行时由 I/f 段标定写入） */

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
float angle_adc_get_theta_e_raw(void);          /* 无零偏/方向的原生电角度，供零位标定 */
float angle_adc_get_speed_rpm(void);            /* 机械转速 rpm（已含方向） */
void  angle_adc_set_elec_offset(float offset_rad);
void  angle_adc_set_elec_dir(float dir);

#endif /* ANGLE_ADC_H */
