/**
  ******************************************************************************
  * @file    curr_adc.c
  * @brief   三相电流采样（ADC1 注入组，TMR1_CH4 硬件触发）
  *
  * 采样时刻在 PWM 周期中点（零矢量中心），转换完成后进 ADC1_2_3 中断读数据。
  * 注入组固定 3 通道，不要再改长度：序列映射跟着长度变，中断可能不再触发。
  ******************************************************************************
  */

#include "curr_adc.h"

/* 引脚：PC0/1/2 -> ADC1_IN10/11/12 */
#define CURR_ADC             ADC1
#define CURR_ADC_GPIO        GPIOC
#define CURR_ADC_GPIO_PINS   (GPIO_PINS_0 | GPIO_PINS_1 | GPIO_PINS_2)
#define CURR_ADC_CH_U        ADC_CHANNEL_10
#define CURR_ADC_CH_V        ADC_CHANNEL_11
#define CURR_ADC_CH_W        ADC_CHANNEL_12
#define CURR_ADC_SAMPLETIME  ADC_SAMPLETIME_47_5

/* 采样链路：5mΩ 采样电阻 + 20 倍差分放大 + 1.65V 偏置 */
#define CURR_ADC_VREF_MV     3300UL
#define CURR_ADC_RES_MAX     4095UL
#define CURR_ADC_RSENSE_MOHM 5UL
#define CURR_ADC_GAIN        20UL
#define CURR_ADC_BIAS_MV     1650UL

/* 未标定时的标称零点（1.65V -> 2048） */
#define CURR_ADC_BIAS_CODE   ((int16_t)(((int32_t)CURR_ADC_BIAS_MV * (int32_t)CURR_ADC_RES_MAX \
                                         + (int32_t)CURR_ADC_VREF_MV / 2) / (int32_t)CURR_ADC_VREF_MV))

/* 每码对应的电流（mA）：mA = delta_code × SCALE / 4095，当前 1 码 ≈ 8.06mA */
#define CURR_ADC_MA_SCALE    (((int32_t)CURR_ADC_VREF_MV * 1000L) / \
                              ((int32_t)CURR_ADC_RSENSE_MOHM * (int32_t)CURR_ADC_GAIN))

#define CURR_ADC_CAL_SAMPLES  256U   /* 零点标定采样次数 */
#define CURR_ADC_CAL_TOL_CODE 150U   /* 零点允许偏差（码） */
#define CURR_ADC_WAIT_MAX     2000U  /* 软件触发等待上限 */

static uint16_t s_curr_raw[3] = {0U, 0U, 0U};                        /* 最近一次码值 */
static uint16_t s_offset_code[3] = {(uint16_t)CURR_ADC_BIAS_CODE,
                                    (uint16_t)CURR_ADC_BIAS_CODE,
                                    (uint16_t)CURR_ADC_BIAS_CODE};   /* 零点码值 */
static void (*s_done_cb)(void) = (void *)0;                          /* 转换完成回调 */

/* 初始化 ADC1 注入组 */
void curr_adc_init(void)
{
  gpio_init_type        gpio_struct;
  adc_common_config_type adc_common_struct;
  adc_base_config_type  adc_base_struct;

  crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
  gpio_default_para_init(&gpio_struct);
  gpio_struct.gpio_pins = CURR_ADC_GPIO_PINS;
  gpio_struct.gpio_mode = GPIO_MODE_ANALOG;
  gpio_init(CURR_ADC_GPIO, &gpio_struct);

  crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);

  adc_common_default_para_init(&adc_common_struct);
  adc_common_struct.combine_mode = ADC_INDEPENDENT_MODE;
  adc_common_struct.div = ADC_HCLK_DIV_8;
  adc_common_struct.common_dma_mode = ADC_COMMON_DMAMODE_DISABLE;
  adc_common_struct.common_dma_request_repeat_state = FALSE;
  adc_common_struct.sampling_interval = ADC_SAMPLING_INTERVAL_5CYCLES;
  adc_common_struct.tempervintrv_state = FALSE;
  adc_common_struct.vbat_state = FALSE;
  adc_common_config(&adc_common_struct);

  adc_base_default_para_init(&adc_base_struct);
  adc_base_struct.sequence_mode = TRUE;
  adc_base_struct.repeat_mode = FALSE;
  adc_base_struct.data_align = ADC_RIGHT_ALIGNMENT;
  adc_base_struct.ordinary_channel_length = 3;
  adc_base_config(CURR_ADC, &adc_base_struct);
  adc_resolution_set(CURR_ADC, ADC_RESOLUTION_12B);

  /* 注入组序列：U/V/W 一次触发连续转换 */
  adc_preempt_channel_length_set(CURR_ADC, 3U);
  adc_preempt_channel_set(CURR_ADC, CURR_ADC_CH_U, 1U, CURR_ADC_SAMPLETIME);
  adc_preempt_channel_set(CURR_ADC, CURR_ADC_CH_V, 2U, CURR_ADC_SAMPLETIME);
  adc_preempt_channel_set(CURR_ADC, CURR_ADC_CH_W, 3U, CURR_ADC_SAMPLETIME);

  /* 校准期间先关闭触发源 */
  adc_preempt_conversion_trigger_set(CURR_ADC,
                                     ADC_PREEMPT_TRIG_TMR1CH4,
                                     ADC_PREEMPT_TRIG_EDGE_NONE);

  adc_enable(CURR_ADC, TRUE);
  {
    uint32_t wait = 1000000UL;
    while((adc_flag_get(CURR_ADC, ADC_RDY_FLAG) == RESET) && (wait > 0UL))
    {
      wait--;
    }
  }

  adc_calibration_init(CURR_ADC);
  {
    uint32_t wait = 1000000UL;
    while(adc_calibration_init_status_get(CURR_ADC) && (wait > 0UL))
    {
      wait--;
    }
  }
  adc_calibration_start(CURR_ADC);
  {
    uint32_t wait = 1000000UL;
    while(adc_calibration_status_get(CURR_ADC) && (wait > 0UL))
    {
      wait--;
    }
  }

  /* 打开 TMR1_CH4 上升沿触发（PWM 周期中点） */
  adc_preempt_conversion_trigger_set(CURR_ADC,
                                     ADC_PREEMPT_TRIG_TMR1CH4,
                                     ADC_PREEMPT_TRIG_EDGE_RISING);

  adc_flag_clear(CURR_ADC, ADC_PCCE_FLAG);
  adc_interrupt_enable(CURR_ADC, ADC_PCCE_INT, TRUE);
  /* 优先级必须高于 RTT 临界区屏蔽的等级，否则打印会挡住 FOC 中断 */
  nvic_irq_enable(ADC1_2_3_IRQn, 1, 0);
}

/* 注册转换完成回调 */
void curr_adc_set_done_callback(void (*cb)(void))
{
  s_done_cb = cb;
}

/* ADC 中断：读三相数据并通知上层 */
void ADC1_2_3_IRQHandler(void)
{
  if(adc_flag_get(CURR_ADC, ADC_PCCE_FLAG) != RESET)
  {
    adc_flag_clear(CURR_ADC, ADC_PCCE_FLAG);

    s_curr_raw[CURR_PHASE_U] = adc_preempt_conversion_data_get(CURR_ADC,
                                                              ADC_PREEMPT_CHANNEL_1);
    s_curr_raw[CURR_PHASE_V] = adc_preempt_conversion_data_get(CURR_ADC,
                                                              ADC_PREEMPT_CHANNEL_2);
    s_curr_raw[CURR_PHASE_W] = adc_preempt_conversion_data_get(CURR_ADC,
                                                              ADC_PREEMPT_CHANNEL_3);

    if(s_done_cb != (void *)0)
    {
      s_done_cb();
    }
  }
}

/* 软件触发一次三相采样并等待完成（仅标定用） */
static void curr_adc_sample(void)
{
  uint32_t wait_cnt;

  adc_flag_clear(CURR_ADC, ADC_PCCE_FLAG);
  adc_preempt_software_trigger_enable(CURR_ADC, TRUE);

  wait_cnt = CURR_ADC_WAIT_MAX;
  while(adc_flag_get(CURR_ADC, ADC_PCCE_FLAG) == RESET)
  {
    if(wait_cnt == 0U)
    {
      break;
    }
    wait_cnt--;
  }
  adc_flag_clear(CURR_ADC, ADC_PCCE_FLAG);

  s_curr_raw[CURR_PHASE_U] = adc_preempt_conversion_data_get(CURR_ADC,
                                                            ADC_PREEMPT_CHANNEL_1);
  s_curr_raw[CURR_PHASE_V] = adc_preempt_conversion_data_get(CURR_ADC,
                                                            ADC_PREEMPT_CHANNEL_2);
  s_curr_raw[CURR_PHASE_W] = adc_preempt_conversion_data_get(CURR_ADC,
                                                            ADC_PREEMPT_CHANNEL_3);
}

/* 零点标定：电机静止、零矢量时记录每相零电流码值 */
uint8_t curr_adc_calibrate(void)
{
  uint32_t sum_code[3] = {0U, 0U, 0U};
  uint16_t avg_code[3];
  uint16_t sample_index;
  uint8_t  phase;
  int32_t  deviation_code;
  uint8_t  is_ok = 1U;

  /* 标定期间独占 ADC：关闭硬件触发与完成中断 */
  adc_interrupt_enable(CURR_ADC, ADC_PCCE_INT, FALSE);
  adc_preempt_conversion_trigger_set(CURR_ADC,
                                     ADC_PREEMPT_TRIG_TMR1CH4,
                                     ADC_PREEMPT_TRIG_EDGE_NONE);

  for (sample_index = 0U; sample_index < CURR_ADC_CAL_SAMPLES; sample_index++)
  {
    curr_adc_sample();

    for (phase = 0U; phase < 3U; phase++)
    {
      sum_code[phase] += s_curr_raw[phase];
    }
  }

  for (phase = 0U; phase < 3U; phase++)
  {
    avg_code[phase] = (uint16_t)((sum_code[phase] + CURR_ADC_CAL_SAMPLES / 2U)
                                 / CURR_ADC_CAL_SAMPLES);
  }

  /* 任一路偏离过大则整体回退到标称零点 */
  for (phase = 0U; phase < 3U; phase++)
  {
    deviation_code = (int32_t)avg_code[phase] - (int32_t)CURR_ADC_BIAS_CODE;

    if ((deviation_code > (int32_t)CURR_ADC_CAL_TOL_CODE) ||
        (deviation_code < -(int32_t)CURR_ADC_CAL_TOL_CODE))
    {
      is_ok = 0U;
      break;
    }
  }

  for (phase = 0U; phase < 3U; phase++)
  {
    s_offset_code[phase] = (is_ok != 0U) ? avg_code[phase]
                                         : (uint16_t)CURR_ADC_BIAS_CODE;
  }

  /* 恢复硬件触发与中断 */
  adc_flag_clear(CURR_ADC, ADC_PCCE_FLAG);
  adc_preempt_conversion_trigger_set(CURR_ADC,
                                     ADC_PREEMPT_TRIG_TMR1CH4,
                                     ADC_PREEMPT_TRIG_EDGE_RISING);
  adc_interrupt_enable(CURR_ADC, ADC_PCCE_INT, TRUE);

  return is_ok;
}

/* 取某相电流（mA）：mA = (raw - offset) × SCALE / 4095 */
int16_t curr_adc_get_amp(uint8_t phase)
{
  int32_t delta_code;

  if (phase > CURR_PHASE_W)
  {
    return 0;
  }

  delta_code = (int32_t)s_curr_raw[phase] - (int32_t)s_offset_code[phase];

  return (int16_t)((delta_code * CURR_ADC_MA_SCALE) / (int32_t)CURR_ADC_RES_MAX);
}
