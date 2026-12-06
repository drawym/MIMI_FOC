/**
  **************************************************************************
  * @file     tmr1_pwm.c
  * @brief    TMR1 三相中心对称互补 PWM（10kHz，带死区）
  *
  *  CH4 只产生内部比较事件，在周期中点触发 ADC 注入组，不占中断。
  **************************************************************************
  */

#include "tmr1_pwm.h"

#define TMR1_OUT_GPIOA_PINS   (GPIO_PINS_8 | GPIO_PINS_9 | GPIO_PINS_10)   /* CH1/2/3 */
#define TMR1_OUT_GPIOB_PINS   (GPIO_PINS_13 | GPIO_PINS_14 | GPIO_PINS_15)  /* CH1N/2N/3N */

static uint16_t s_pwm_arr = TMR1_PWM_ARR;

/* 初始化 TMR1 三相互补 PWM */
void tmr1_pwm_init(void)
{
  gpio_init_type gpio_init_struct;
  tmr_output_config_type tmr_output_struct;
  tmr_brkdt_config_type tmr_brkdt_struct;
  uint32_t period;

  crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

  /* 上电先把六路拉低（关断） */
  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_pins = TMR1_OUT_GPIOA_PINS;
  gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
  gpio_init(GPIOA, &gpio_init_struct);
  gpio_bits_reset(GPIOA, TMR1_OUT_GPIOA_PINS);

  gpio_init_struct.gpio_pins = TMR1_OUT_GPIOB_PINS;
  gpio_init(GPIOB, &gpio_init_struct);
  gpio_bits_reset(GPIOB, TMR1_OUT_GPIOB_PINS);

  /* 时基：中心对齐，f = CLK/(2×(ARR+1)) */
  period = (TMR1_CLK_HZ / (2UL * TMR1_PWM_FREQ_HZ)) - 1UL;
  s_pwm_arr = (uint16_t)period;

  tmr_base_init(TMR1, (uint16_t)period, 0);
  tmr_cnt_dir_set(TMR1, TMR_COUNT_TWO_WAY_1);

  /* 三相互补输出 */
  tmr_output_default_para_init(&tmr_output_struct);
  tmr_output_struct.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
  tmr_output_struct.oc_output_state = TRUE;
  tmr_output_struct.occ_output_state = TRUE;
  tmr_output_struct.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
  tmr_output_struct.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;
  tmr_output_struct.oc_idle_state = FALSE;
  tmr_output_struct.occ_idle_state = FALSE;

  tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &tmr_output_struct);
  tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, (uint16_t)(period / 2));
  tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_2, &tmr_output_struct);
  tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, (uint16_t)(period / 2));
  tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_3, &tmr_output_struct);
  tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, (uint16_t)(period / 2));

  /* CCR 预装载：新占空比在下次更新事件生效 */
  tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
  tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
  tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);

  /* 死区 */
  tmr_brkdt_default_para_init(&tmr_brkdt_struct);
  tmr_brkdt_struct.deadtime = (uint8_t)TMR1_DEADTIME_DTC;
  tmr_brkdt_struct.brk_enable = FALSE;
  tmr_brkdt_struct.fcsodis_state = TRUE;
  tmr_brkdt_struct.fcsoen_state = TRUE;
  tmr_brkdt_struct.auto_output_enable = FALSE;
  tmr_brkdt_struct.brk_polarity = TMR_BRK_INPUT_ACTIVE_HIGH;
  tmr_brkdt_struct.wp_level = TMR_WP_OFF;
  tmr_brkdt_config(TMR1, &tmr_brkdt_struct);

  /* 切到 MUX1 */
  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_pins = TMR1_OUT_GPIOA_PINS;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
  gpio_init(GPIOA, &gpio_init_struct);
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE8, GPIO_MUX_1);
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE9, GPIO_MUX_1);
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE10, GPIO_MUX_1);

  gpio_init_struct.gpio_pins = TMR1_OUT_GPIOB_PINS;
  gpio_init(GPIOB, &gpio_init_struct);
  gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE13, GPIO_MUX_1);
  gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE14, GPIO_MUX_1);
  gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE15, GPIO_MUX_1);

  /* CH4：顶点前 1 点产生上升沿，硬件触发 ADC（OC4E 必须为 TRUE） */
  tmr_output_struct.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_B;
  tmr_output_struct.oc_output_state = TRUE;
  tmr_output_struct.occ_output_state = FALSE;
  tmr_output_struct.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
  tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_4, &tmr_output_struct);
  tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_4, (uint16_t)(s_pwm_arr - 1U));

  tmr_output_enable(TMR1, TRUE);
  tmr_counter_enable(TMR1, TRUE);
}

/* 设置某相比较值：ch 1=U 2=V 3=W */
void tmr1_pwm_set_ccr(uint8_t ch, uint16_t ccr)
{
  if (ccr > s_pwm_arr)
  {
    ccr = s_pwm_arr;
  }

  switch (ch)
  {
    case 1: tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, ccr); break;
    case 2: tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, ccr); break;
    case 3: tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, ccr); break;
    default: break;
  }
}
