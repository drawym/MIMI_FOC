/**
  ******************************************************************************
  * @file    angle_adc.h
  * @brief   模拟量角度反馈：电机模拟输出口（PA0 / ADC2_IN0）
  *
  * 电机每转一圈，模拟输出口给 0~VDD 的线性电压：一圈内单调上升，过零处跳变。
  * ADC2 跑 repeat 连续转换，10kHz FOC 中断里只读结果，不做任何轮询。
  * 上电调 angle_adc_calibrate()：强拖 1.2 圈，自动量出实际量程
  * （raw_min ~ raw_max），避免"标称 0~3.3V、实际只到 3.1V"带来的角度误差。
  ******************************************************************************
  */

#ifndef ANGLE_ADC_H
#define ANGLE_ADC_H

#include "at32f435_437.h"

/* ---------------- 机械与电气参数 ---------------- */
#define ANGLE_POLE_PAIRS        7               /* 极对数，机械角 × Pn = 电角度 */
#define ANGLE_ELEC_OFFSET       0.0f            /* 电角度零偏 rad（标定后自动写入） */
#define ANGLE_ELEC_DIR          1.0f            /* 电角度方向 +1/-1（标定后自动写入） */
#define ANGLE_VBUS              12.0f           /* 母线电压 V，标定时把电压换成占空比 */

/* ---------------- ADC 量程 ---------------- */
#define ANGLE_ADC_FULL_SCALE    4095.0f         /* 12 位满量程码值 */
#define ANGLE_ADC_VREF_MV       3300UL          /* 参考电压 mV，仅用于打印换算 */
#define ANGLE_RAW_MIN_DEFAULT   0.0f            /* 未标定时的量程下限 */
#define ANGLE_RAW_MAX_DEFAULT   4095.0f         /* 未标定时的量程上限 */

/* ---------------- 采样与测速 ---------------- */
#define ANGLE_FOC_HZ            10000U                      /* FOC 中断频率 */
#define ANGLE_FOC_DT            (1.0f / 10000.0f)           /* 每拍 100us */
#define ANGLE_SPD_TAPS          10U                         /* 测速窗口：10 个 1ms 样本 = 10ms */
#define ANGLE_SPD_OUT_TICKS     10U                         /* 每 10 拍（1ms）出一个速度 */
#define ANGLE_SPD_LPF           0.30f                       /* 转速一阶滤波：0~1，1=不滤 */

/* ---------------- 上电量程标定（预定位 -> 升频强拖多圈） ----------------
 * 时序：0.5s 预定位（矢量固定，把转子吸到已知位置）
 *       -> 3s 升频（电频率 1Hz 线性升到 4Hz，电压按 V/f 同步上升）
 *       -> 保持 4Hz 转到累计 3 圈机械角，全程统计 ADC 上下限。
 * 电压公式沿用早期 V/F 启动的验证值：V = 0.8V + 0.05V/Hz（相电压峰值）。
 * 预定位电压太低是"强拖只抖一下"的最常见原因：0.2V 破不了齿槽力矩。 */
#define ANGLE_CAL_EN            1               /* 1=上电自动标定；0=跳过，用默认量程 */
#define ANGLE_CAL_ALIGN_TICKS   5000U           /* 预定位 0.5s */
#define ANGLE_CAL_RAMP_TICKS    30000U          /* 升频 3s */
#define ANGLE_CAL_FREQ_START    1.0f            /* 起步电频率 Hz（越小越容易捕获） */
#define ANGLE_CAL_FREQ_END      4.0f            /* 目标电频率 Hz（4/7 对极 ≈ 34rpm） */
#define ANGLE_CAL_V_BOOST       0.80f           /* 低频电压提升 V，决定启动电流 */
#define ANGLE_CAL_K_VF          0.05f           /* V/f 斜率 V per Hz */
#define ANGLE_CAL_TURNS         3.0f            /* 强拖机械圈数，多几圈量程更稳 */

/* 同步看门狗：每 100ms 比较"实测转角 vs 给定转角"，跟不上就升压 */
#define ANGLE_CAL_CHECK_TICKS   1000U           /* 100ms 一次 */
#define ANGLE_CAL_SYNC_RATIO    0.40f           /* 实测 < 期望的 40% 判为失步 */
#define ANGLE_CAL_VOLT_STEP     0.25f           /* 每次失步升压 V */
#define ANGLE_CAL_VOLT_MAX      3.00f           /* 相电压峰值上限 V */

#define ANGLE_CAL_MIN_SPAN      1500.0f         /* 量程跨度下限（码），低于判标定失败 */
#define ANGLE_CAL_TIMEOUT_MS    20000U          /* 标定超时保护（正常约 7s） */
#define ANGLE_CAL_LOG           1               /* 1=用串口打印标定过程与结果 */

/* ADC2 使能/校准的等待上限（循环次数） */
#define ANGLE_ADC_INIT_WAIT     100000U

/* ---------------- 标定状态机 ---------------- */
#define ANGLE_CAL_IDLE          0U              /* 空闲：正常输出角度 */
#define ANGLE_CAL_SPIN          2U              /* 强拖中：矢量旋转并统计量程 */

void     angle_adc_init(void);
void     angle_adc_calibrate(void);             /* 上电调用：强拖一圈标定量程 */
void     angle_adc_step(void);                  /* FOC 中断里调用：采 PA0 并更新角度/转速 */
void     angle_adc_speed_reset(void);           /* 测速基准清零 */

float    angle_adc_get_theta_e(void);           /* FOC 用电角度 0~2pi */
float    angle_adc_get_theta_e_raw(void);       /* 不带零偏/方向的原生电角度，供标定 */
float    angle_adc_get_speed_rpm(void);         /* 机械转速 rpm */
uint16_t angle_adc_get_raw(void);               /* 最近一次原始码值 */
void     angle_adc_get_range(uint16_t *raw_min, uint16_t *raw_max);
void     angle_adc_set_range(uint16_t raw_min, uint16_t raw_max);
void     angle_adc_set_elec_offset(float offset_rad);
void     angle_adc_set_elec_dir(float dir);

#endif /* ANGLE_ADC_H */
