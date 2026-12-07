/**
  ******************************************************************************
  * @file    angle_adc.c
  * @brief   模拟量角度反馈：PA0 电压 → 机械角 / 电角度 / 转速
  *
  * 数据流：ADC2 repeat 连续转换（PA0）→ angle_adc_step() 只读数据寄存器
  *        → 归一化得机械角比例 → 乘极对数得电角度。
  * 转速：每 1ms 存一个样本，用 10ms 滑窗差分。
  * 标定：强拖 1.2 圈，记录码值上下限，替代标称的 0~4095。
  *
  * 刻意与 ADC1 的电流采样完全分开：ADC1 注入组只做三相电流，不要改它的长度。
  * 中断里禁止任何轮询等待：ADC2 若不出结果，只读寄存器会拿到旧值，绝不会拖垮 FOC。
  ******************************************************************************
  */

#include "angle_adc.h"
#include "tmr1_pwm.h"

#include <math.h>
#include <rtthread.h>

#define TWO_PI             6.2831853f
#define SQRT3_BY_2         0.86602540f      /* 三相正弦的 √3/2 */
#define CCR_HALF           ((uint16_t)((TMR1_PWM_ARR + 1U) / 2U))

/* 角度采样硬件：ADC2 规则组单通道，PA0 = ADC2_IN0 */
#define ANGLE_ADC            ADC2
#define ANGLE_ADC_GPIO       GPIOA
#define ANGLE_ADC_GPIO_PINS  GPIO_PINS_0
#define ANGLE_ADC_CH         ADC_CHANNEL_0
#define ANGLE_ADC_SAMPLETIME ADC_SAMPLETIME_24_5

/* 强拖总电角度：机械 1.2 圈 × 极对数 × 2π */
#define ANGLE_CAL_TOTAL_RAD  (ANGLE_CAL_TURNS * TWO_PI * (float)ANGLE_POLE_PAIRS)

static float    s_raw_f       = 0.0f;    /* 最近一次码值（不做滤波） */
static float    s_raw_min     = ANGLE_RAW_MIN_DEFAULT;   /* 量程下限（码） */
static float    s_raw_max     = ANGLE_RAW_MAX_DEFAULT;   /* 量程上限（码） */
static float    s_elec_offset = ANGLE_ELEC_OFFSET;       /* 电角度零偏 rad */
static float    s_elec_dir    = ANGLE_ELEC_DIR;          /* 电角度方向 +1/-1 */

static float    s_speed_rpm   = 0.0f;    /* 滤波后的机械转速 rpm */
static float    s_ring_raw[ANGLE_SPD_TAPS];   /* 测速滑窗内的码值样本 */
static uint32_t s_ring_tick[ANGLE_SPD_TAPS];  /* 对应样本的拍号 */
static uint8_t  s_ring_idx    = 0U;      /* 下一个写入位置 */
static uint8_t  s_ring_fill   = 0U;      /* 已填充样本数 */
static uint8_t  s_sub_cnt     = 0U;      /* 每 10 拍出一次速度 */
static uint32_t s_foc_tick    = 0U;      /* 100us 拍号 */
static uint16_t s_last_raw    = 0U;      /* 最近一次原始码值 */

/* 标定状态：主线程置位，中断里推进 */
static volatile uint8_t s_cal_state = ANGLE_CAL_IDLE;
static uint32_t s_cal_tick    = 0U;      /* 标定已走拍数（含预定位段） */
static float    s_cal_theta   = 0.0f;    /* 强拖当前电角度给定 */
static float    s_cal_theta_p = 0.0f;    /* 上次同步检查时的电角度 */
static uint16_t s_cal_raw_p   = 0U;      /* 上次同步检查时的码值 */
static float    s_cal_rmin    = 4095.0f; /* 强拖中采到的最小码值 */
static float    s_cal_rmax    = 0.0f;    /* 强拖中采到的最大码值 */
static float    s_cal_boost   = ANGLE_CAL_V_BOOST;  /* 当前低频电压提升 V（失步时上调） */
static uint32_t s_cal_check   = 0U;      /* 下一次同步检查的拍号 */
static uint8_t  s_cal_sync    = 0U;      /* 同步检查通过的次数 */
static uint8_t  s_cal_ok      = 0U;      /* 1=标定成功，0=回退默认量程 */

/* 整圈对应的码值跨度：标定值优先，异常时退回满量程 */
static float angle_span(void)
{
  float span = s_raw_max - s_raw_min;

  if (span < 1.0f)
  {
    span = ANGLE_ADC_FULL_SCALE;
  }

  return span;
}

/* 码值 -> 一圈内的机械角比例 0~1，跨零处自然折回 */
static float angle_fraction(void)
{
  float frac = (s_raw_f - s_raw_min) / angle_span();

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

/* 占空比 -> CCR，钳到 0~ARR */
static uint16_t duty_to_ccr(float duty)
{
  float code;

  if (duty < 0.0f)
  {
    duty = 0.0f;
  }
  if (duty > 1.0f)
  {
    duty = 1.0f;
  }

  code = duty * (float)(TMR1_PWM_ARR + 1U);
  if (code > (float)TMR1_PWM_ARR)
  {
    code = (float)TMR1_PWM_ARR;
  }

  return (uint16_t)code;
}

/* 按给定电角度和相电压幅值输出三相；volt=0 即 50% 零矢量
 * 与闭环（模型 tABC = 0.5 - v/Vbus）同符号、同中点注入，转向和幅值才对得上 */
static void cal_write_vector(float theta_e, float volt)
{
  float u_alpha;    /* alpha 轴电压指令 */
  float u_beta;     /* beta 轴电压指令 */
  float ua;         /* U 相电压 */
  float ub;         /* V 相电压 */
  float uc;         /* W 相电压 */
  float vmin;       /* 三相最小值 */
  float vmax;       /* 三相最大值 */
  float voff;       /* 中点注入偏移 */

  if (volt <= 0.0f)
  {
    tmr1_pwm_set_ccr(TMR1_CH_U, CCR_HALF);
    tmr1_pwm_set_ccr(TMR1_CH_V, CCR_HALF);
    tmr1_pwm_set_ccr(TMR1_CH_W, CCR_HALF);
    return;
  }

  u_alpha = volt * cosf(theta_e);
  u_beta  = volt * sinf(theta_e);

  /* 反 Clark：αβ -> 三相 */
  ua = u_alpha;
  ub = -0.5f * u_alpha + SQRT3_BY_2 * u_beta;
  uc = -0.5f * u_alpha - SQRT3_BY_2 * u_beta;

  /* 中点注入：三相整体搬正，母线电压利用率从 Vbus/2 提到 Vbus/√3 */
  vmin = (ua < ub) ? ua : ub;
  if (uc < vmin)
  {
    vmin = uc;
  }
  vmax = (ua > ub) ? ua : ub;
  if (uc > vmax)
  {
    vmax = uc;
  }
  voff = -0.5f * (vmax + vmin);

  /* 占空比：duty = 0.5 - (u + voff)/Vbus，与模型输出同符号 */
  tmr1_pwm_set_ccr(TMR1_CH_U, duty_to_ccr(0.5f - (ua + voff) / ANGLE_VBUS));
  tmr1_pwm_set_ccr(TMR1_CH_V, duty_to_ccr(0.5f - (ub + voff) / ANGLE_VBUS));
  tmr1_pwm_set_ccr(TMR1_CH_W, duty_to_ccr(0.5f - (uc + voff) / ANGLE_VBUS));
}

/* 标定一拍：预定位 -> 升频强拖 -> 统计量程 + 同步看门狗 */
static void cal_spin_step(void)
{
  float    freq_hz;     /* 当前电频率 Hz */
  float    volt;        /* 当前相电压峰值 V */
  float    d_field;     /* 本检查窗内给定电角度增量（期望） */
  float    d_meas;      /* 本检查窗内实测电角度增量 */
  float    ratio;       /* 实测 / 期望 */
  uint32_t ramp;        /* 升频段已走拍数 */

  s_cal_tick++;

  /* ---- 阶段一：预定位，矢量固定在 0 电角度，把转子吸住 ---- */
  if (s_cal_tick <= ANGLE_CAL_ALIGN_TICKS)
  {
    s_cal_theta = 0.0f;
    cal_write_vector(0.0f, s_cal_boost);
    return;                                 /* 预定位期间不统计量程 */
  }

  /* ---- 阶段二：升频强拖 ---- */
  ramp = s_cal_tick - ANGLE_CAL_ALIGN_TICKS;

  if (ramp == 1U)                           /* 刚进强拖：清统计与检查基准 */
  {
    s_cal_rmin    = (float)s_last_raw;
    s_cal_rmax    = (float)s_last_raw;
    s_cal_theta_p = s_cal_theta;
    s_cal_raw_p   = s_last_raw;
    s_cal_check   = s_cal_tick + ANGLE_CAL_CHECK_TICKS;
  }

  if (ramp > ANGLE_CAL_RAMP_TICKS)
  {
    ramp = ANGLE_CAL_RAMP_TICKS;
  }

  /* 电频率线性上升：从 1Hz 慢慢升到 4Hz，转子始终跟得住 */
  freq_hz = ANGLE_CAL_FREQ_START
          + (ANGLE_CAL_FREQ_END - ANGLE_CAL_FREQ_START)
            * ((float)ramp / (float)ANGLE_CAL_RAMP_TICKS);

  /* 角度积分 Δθ = 2π·f·Ts，电压按 V = boost + Kvf·f 同步上升 */
  s_cal_theta += TWO_PI * freq_hz * ANGLE_FOC_DT;
  volt = s_cal_boost + ANGLE_CAL_K_VF * freq_hz;
  cal_write_vector(s_cal_theta, volt);

  /* 量程统计：直接用原始码值，峰值才不会被滤波削掉 */
  if ((float)s_last_raw < s_cal_rmin)
  {
    s_cal_rmin = (float)s_last_raw;
  }
  if ((float)s_last_raw > s_cal_rmax)
  {
    s_cal_rmax = (float)s_last_raw;
  }

  /* ---- 同步看门狗：每 100ms 比一次实测转角与给定转角 ---- */
  if (s_cal_tick >= s_cal_check)
  {
    d_field = s_cal_theta - s_cal_theta_p;

    /* 码值差归一化成圈数，跨零折回；再折算成电角度 */
    d_meas = ((float)s_last_raw - (float)s_cal_raw_p) / ANGLE_ADC_FULL_SCALE;
    while (d_meas > 0.5f)
    {
      d_meas -= 1.0f;
    }
    while (d_meas < -0.5f)
    {
      d_meas += 1.0f;
    }
    d_meas = fabsf(d_meas) * TWO_PI * (float)ANGLE_POLE_PAIRS;
    d_field = fabsf(d_field);

    if (d_field > 1e-3f)
    {
      ratio = d_meas / d_field;

      if (ratio < ANGLE_CAL_SYNC_RATIO)
      {
        /* 转子跟不上：升一档电压，最多升到上限，仍不行就判失败 */
        if ((s_cal_boost + ANGLE_CAL_K_VF * ANGLE_CAL_FREQ_END) < ANGLE_CAL_VOLT_MAX)
        {
          s_cal_boost += ANGLE_CAL_VOLT_STEP;
        }
        else
        {
          s_cal_state = ANGLE_CAL_IDLE;
          s_cal_ok    = 0U;
          return;
        }
      }
      else
      {
        s_cal_ok = 1U;                      /* 至少有窗口在同步跟随 */
        if (s_cal_sync < 255U)
        {
          s_cal_sync++;
        }
      }
    }

    s_cal_theta_p = s_cal_theta;
    s_cal_raw_p   = s_last_raw;
    s_cal_check  += ANGLE_CAL_CHECK_TICKS;
  }

  /* 圈数够了：结束 */
  if (s_cal_theta >= ANGLE_CAL_TOTAL_RAD)
  {
    s_cal_state = ANGLE_CAL_IDLE;
  }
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

/* 初始化：配 ADC2，量程回默认值，测速清零 */
void angle_adc_init(void)
{
  s_raw_f     = 0.0f;
  s_raw_min   = ANGLE_RAW_MIN_DEFAULT;
  s_raw_max   = ANGLE_RAW_MAX_DEFAULT;
  s_last_raw  = 0U;
  s_cal_state = ANGLE_CAL_IDLE;

  angle_adc_hw_init();
  angle_adc_speed_reset();

#if (ANGLE_CAL_LOG != 0)
  /* 上电先报一次 ADC2 读数：恒为 0 或 4095 说明 ADC2 根本没在转换 */
  rt_kprintf("[ANGLE] adc2 ready, raw=%d\n",
             (int)adc_ordinary_conversion_data_get(ANGLE_ADC));
#endif
}

/* 测速基准清零 */
void angle_adc_speed_reset(void)
{
  uint8_t i;

  for (i = 0U; i < ANGLE_SPD_TAPS; i++)
  {
    s_ring_raw[i]  = s_raw_f;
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
  float    old_raw;
  uint32_t old_tick;
  uint32_t n;
  float    df;
  float    rpm;

  if (s_ring_fill < ANGLE_SPD_TAPS)
  {
    return;
  }

  old_raw  = s_ring_raw[s_ring_idx];
  old_tick = s_ring_tick[s_ring_idx];

  n = s_foc_tick - old_tick;
  if (n == 0U)
  {
    return;
  }

  /* 归一化成"圈数"，跨零时差超过半圈就折回 */
  df = (s_raw_f - old_raw) / angle_span();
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

/* 读回最近一次转换结果。ADC2 跑在 repeat 模式，读寄存器即可，不做任何等待 */
static uint16_t angle_adc_sample(void)
{
  return adc_ordinary_conversion_data_get(ANGLE_ADC);
}

/* FOC 中断里每 100us 调一次：采一次 PA0，标定推进 / 测速采样 */
void angle_adc_step(void)
{
  uint16_t raw;

  raw = angle_adc_sample();

  s_last_raw = raw;
  s_raw_f    = (float)raw;     /* 不做滤波：跨零处滤波会伪造出速度尖峰 */

  if (s_cal_state == ANGLE_CAL_SPIN)
  {
    cal_spin_step();
  }
  else if (s_cal_state == ANGLE_CAL_IDLE)
  {
    /* 正常运行时，每 10 拍存一个测速样本 */
    s_sub_cnt++;
    if (s_sub_cnt >= ANGLE_SPD_OUT_TICKS)
    {
      s_sub_cnt = 0U;
      angle_speed_step();

      s_ring_raw[s_ring_idx]  = s_raw_f;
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
  }

  s_foc_tick++;
}

/* 上电标定：强拖 1.2 圈，记录实际电压量程 */
void angle_adc_calibrate(void)
{
#if (ANGLE_CAL_EN == 0)
  /* 关掉标定：不转电机，直接用标称满量程 */
  s_raw_min = ANGLE_RAW_MIN_DEFAULT;
  s_raw_max = ANGLE_RAW_MAX_DEFAULT;
  angle_adc_speed_reset();
#else
  uint32_t wait_ms;
  float    span;
  uint16_t lo;
  uint16_t hi;

  /* 1) 预定位 + 强拖：中断里每拍推进角度并统计码值 */
  s_cal_theta   = 0.0f;
  s_cal_theta_p = 0.0f;
  s_cal_raw_p   = s_last_raw;
  s_cal_tick    = 0U;
  s_cal_rmin    = 4095.0f;
  s_cal_rmax    = 0.0f;
  s_cal_boost   = ANGLE_CAL_V_BOOST;
  s_cal_check   = ANGLE_CAL_ALIGN_TICKS + ANGLE_CAL_CHECK_TICKS;
  s_cal_sync    = 0U;
  s_cal_ok      = 0U;
  s_cal_state   = ANGLE_CAL_SPIN;

#if (ANGLE_CAL_LOG != 0)
  rt_kprintf("[ANGLE] cal start, raw=%d\n", (int)s_last_raw);
#endif

  wait_ms = 0U;
  while ((s_cal_state == ANGLE_CAL_SPIN) && (wait_ms < ANGLE_CAL_TIMEOUT_MS))
  {
    rt_thread_mdelay(10);
    wait_ms += 10U;
  }

  /* 2) 停机：回 50% 零矢量，等转子停稳 */
  s_cal_state = ANGLE_CAL_IDLE;
  cal_write_vector(0.0f, 0.0f);
  rt_thread_mdelay(300);

  /* 3) 校验并落地量程：跨度太小或从未同步上，判标定失败 */
  span = s_cal_rmax - s_cal_rmin;
  if ((span >= ANGLE_CAL_MIN_SPAN) && (s_cal_ok != 0U) && (s_cal_sync >= 2U))
  {
    s_raw_min = s_cal_rmin;
    s_raw_max = s_cal_rmax;
  }
  else
  {
    s_raw_min = ANGLE_RAW_MIN_DEFAULT;
    s_raw_max = ANGLE_RAW_MAX_DEFAULT;
    s_cal_ok  = 0U;
  }

  angle_adc_speed_reset();

#if (ANGLE_CAL_LOG != 0)
  lo = (uint16_t)s_raw_min;
  hi = (uint16_t)s_raw_max;
  rt_kprintf("[ANGLE] ok=%d raw %d~%d span %d, V %d~%dmV, boost=%dmV, sync=%d, ticks=%d\n",
             (int)s_cal_ok, (int)lo, (int)hi, (int)(hi - lo),
             (int)((uint32_t)lo * ANGLE_ADC_VREF_MV / 4095UL),
             (int)((uint32_t)hi * ANGLE_ADC_VREF_MV / 4095UL),
             (int)(s_cal_boost * 1000.0f),
             (int)s_cal_sync,
             (int)s_cal_tick);
#endif
#endif /* ANGLE_CAL_EN */
}

/* FOC 用电角度 0~2pi */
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

/* 最近一次原始码值 */
uint16_t angle_adc_get_raw(void)
{
  return s_last_raw;
}

/* 取当前量程（码） */
void angle_adc_get_range(uint16_t *raw_min, uint16_t *raw_max)
{
  if (raw_min != 0)
  {
    *raw_min = (uint16_t)s_raw_min;
  }
  if (raw_max != 0)
  {
    *raw_max = (uint16_t)s_raw_max;
  }
}

/* 手动写入量程：已知实测值时可跳过自动标定 */
void angle_adc_set_range(uint16_t raw_min, uint16_t raw_max)
{
  if ((raw_max > raw_min) && ((raw_max - raw_min) >= (uint16_t)ANGLE_CAL_MIN_SPAN))
  {
    s_raw_min = (float)raw_min;
    s_raw_max = (float)raw_max;
  }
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
