/**
  ******************************************************************************
  * @file    angle_adc.c
  * @brief   模拟量角度反馈：PA0 电压 → 机械角 / 电角度 / 转速
  *
  * 数据流：ADC2 repeat 连续转换(PA0) → angle_adc_step() 只读数据寄存器
  *        → 码值/4095 得一圈内比例 → 乘极对数得电角度。
  * 转速：每 1ms 存一个样本，用 10ms 滑窗差分。
  *
  * 刻意与 ADC1 的电流采样完全分开：ADC1 注入组只做三相电流，不要改它的长度。
  * 中断里禁止任何轮询等待：ADC2 不出结果时只读到旧值，绝不会拖垮 FOC。
  ******************************************************************************
  */

#include "angle_adc.h"

#define TWO_PI              6.2831853f      /* 2π */

/* 角度采样硬件：ADC2 规则组单通道，PA0 = ADC2_IN0 */
#define ANGLE_ADC            ADC2
#define ANGLE_ADC_GPIO       GPIOA
#define ANGLE_ADC_GPIO_PINS  GPIO_PINS_0
#define ANGLE_ADC_CH         ADC_CHANNEL_0
#define ANGLE_ADC_SAMPLETIME ADC_SAMPLETIME_24_5

static float    s_raw         = 0.0f;    /* 最近一次码值（不做滤波） */
static float    s_elec_offset = ANGLE_ELEC_OFFSET;  /* 电角度零偏 rad */
static float    s_elec_dir    = ANGLE_ELEC_DIR;     /* 电角度方向 +1/-1 */
static float    s_speed_rpm   = 0.0f;    /* 滤波后的机械转速 rpm */

static float    s_ring_raw[ANGLE_SPD_TAPS];   /* 测速滑窗内的码值样本 */
static uint32_t s_ring_tick[ANGLE_SPD_TAPS];  /* 对应样本的拍号 */
static uint8_t  s_ring_idx  = 0U;             /* 下一个写入位置 */
static uint8_t  s_ring_fill = 0U;             /* 已填充样本数 */
static uint8_t  s_sub_cnt   = 0U;             /* 1ms 分频计数 */
static uint32_t s_foc_tick  = 0U;             /* 100us 拍号 */

/* 码值 → 一圈内比例 0~1，跨零处自然折回 */
static float angle_fraction(void)
{
  float frac = s_raw / ANGLE_ADC_FULL_SCALE;

  while (frac >= 1.0f)
  {
    frac -= 1.0f;
  }
  while (frac < 0.0f)
  {
    frac += 1.0f;
  }

  return frac;
}

/* 读回最近一次转换结果。ADC2 跑在 repeat 模式，读寄存器即可，不做任何等待 */
static uint16_t angle_adc_sample(void)
{
  return adc_ordinary_conversion_data_get(ANGLE_ADC);
}

/* 初始化 ADC2 规则组：只采 PA0，repeat 连续转换，与 ADC1 的电流采样互不相干 */
static void angle_adc_hw_init(void)
{
  gpio_init_type       gpio_struct;
  adc_base_config_type base_struct;
  uint32_t             wait;

  crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
  gpio_default_para_init(&gpio_struct);
  gpio_struct.gpio_pins = ANGLE_ADC_GPIO_PINS;
  gpio_struct.gpio_mode = GPIO_MODE_ANALOG;
  gpio_init(ANGLE_ADC_GPIO, &gpio_struct);

  crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);

  adc_base_default_para_init(&base_struct);
  base_struct.sequence_mode = FALSE;          /* 单通道，不用序列 */
  base_struct.repeat_mode = TRUE;             /* 连续转换：中断里只读结果，绝不轮询 */
  base_struct.data_align = ADC_RIGHT_ALIGNMENT;
  base_struct.ordinary_channel_length = 1;
  adc_base_config(ANGLE_ADC, &base_struct);
  adc_resolution_set(ANGLE_ADC, ADC_RESOLUTION_12B);

  adc_ordinary_channel_set(ANGLE_ADC, ANGLE_ADC_CH, 1U, ANGLE_ADC_SAMPLETIME);

  adc_enable(ANGLE_ADC, TRUE);

  /* 三个等待全部带超时：ADC2 出问题也不能把开机卡死 */
  wait = ANGLE_ADC_INIT_WAIT;
  while ((adc_flag_get(ANGLE_ADC, ADC_RDY_FLAG) == RESET) && (wait > 0U))
  {
    wait--;
  }

  adc_calibration_init(ANGLE_ADC);
  wait = ANGLE_ADC_INIT_WAIT;
  while ((adc_calibration_init_status_get(ANGLE_ADC) != RESET) && (wait > 0U))
  {
    wait--;
  }

  adc_calibration_start(ANGLE_ADC);
  wait = ANGLE_ADC_INIT_WAIT;
  while ((adc_calibration_status_get(ANGLE_ADC) != RESET) && (wait > 0U))
  {
    wait--;
  }

  /* 踢一脚软件触发：repeat 模式会自己一直转下去，之后只读数据寄存器 */
  adc_ordinary_software_trigger_enable(ANGLE_ADC, TRUE);
}

/* 初始化：配 ADC2，测速清零 */
void angle_adc_init(void)
{
  angle_adc_hw_init();

  s_raw = (float)angle_adc_sample();   /* 先读一次真实值，测速窗口从当前角度起步 */
  angle_adc_speed_reset();
}

/* 测速基准清零 */
void angle_adc_speed_reset(void)
{
  uint8_t i;

  for (i = 0U; i < ANGLE_SPD_TAPS; i++)
  {
    s_ring_raw[i]  = s_raw;
    s_ring_tick[i] = s_foc_tick;
  }

  s_ring_idx  = 0U;
  s_ring_fill = 0U;
  s_sub_cnt   = 0U;
  s_speed_rpm = 0.0f;
}

/* 每 1ms 用 10ms 滑窗差分一次转速 */
static void angle_speed_step(void)
{
  float    old_raw;   /* 滑窗最老样本的码值 */
  uint32_t old_tick;  /* 该样本的拍号 */
  uint32_t n;         /* 两次样本相隔的拍数 */
  float    df;        /* 相隔的圈数（跨零已折回） */
  float    rpm;       /* 本次算出的转速 */

  if (s_ring_fill < ANGLE_SPD_TAPS)
  {
    return;                                 /* 窗口没填满，先不给速度 */
  }

  old_raw  = s_ring_raw[s_ring_idx];
  old_tick = s_ring_tick[s_ring_idx];

  n = s_foc_tick - old_tick;
  if (n == 0U)
  {
    return;
  }

  /* 归一化成圈数；跨零时差值超过半圈就折回 */
  df = (s_raw - old_raw) / ANGLE_ADC_FULL_SCALE;
  while (df > 0.5f)
  {
    df -= 1.0f;
  }
  while (df < -0.5f)
  {
    df += 1.0f;
  }

  rpm = s_elec_dir * df * 60.0f / ((float)n * ANGLE_FOC_DT);

  s_speed_rpm += (rpm - s_speed_rpm) * ANGLE_SPD_LPF;
}

/* FOC 中断里每 100us 调一次：读一次 PA0，每 1ms 更新一次转速 */
void angle_adc_step(void)
{
  s_raw = (float)angle_adc_sample();   /* 不滤波：跨零处滤波会伪造速度尖峰 */

  s_sub_cnt++;
  if (s_sub_cnt >= ANGLE_SPD_OUT_TICKS)
  {
    s_sub_cnt = 0U;

    angle_speed_step();                 /* 先用最老样本和当前值差分 */

    s_ring_raw[s_ring_idx]  = s_raw;    /* 再覆盖最老样本，窗口整体前移 1ms */
    s_ring_tick[s_ring_idx] = s_foc_tick;

    s_ring_idx++;
    if (s_ring_idx >= ANGLE_SPD_TAPS)
    {
      s_ring_idx = 0U;
    }
    if (s_ring_fill < ANGLE_SPD_TAPS)
    {
      s_ring_fill++;
    }
  }

  s_foc_tick++;
}

/* FOC 用电角度 0~2pi（含零偏与方向） */
float angle_adc_get_theta_e(void)
{
  float theta;

  theta = angle_fraction() * TWO_PI * (float)ANGLE_POLE_PAIRS * s_elec_dir
        + s_elec_offset;

  while (theta >= TWO_PI)
  {
    theta -= TWO_PI;
  }
  while (theta < 0.0f)
  {
    theta += TWO_PI;
  }

  return theta;
}

/* 不带零偏、方向为 +1 的原生电角度（仅供零位标定） */
float angle_adc_get_theta_e_raw(void)
{
  float theta;

  theta = angle_fraction() * TWO_PI * (float)ANGLE_POLE_PAIRS;

  while (theta >= TWO_PI)
  {
    theta -= TWO_PI;
  }

  return theta;
}

/* 机械转速 rpm */
float angle_adc_get_speed_rpm(void)
{
  return s_speed_rpm;
}

/* 写入电角度零偏 */
void angle_adc_set_elec_offset(float offset_rad)
{
  s_elec_offset = offset_rad;
}

/* 写入电角度方向（+1/-1） */
void angle_adc_set_elec_dir(float dir)
{
  s_elec_dir = (dir < 0.0f) ? -1.0f : 1.0f;
}
