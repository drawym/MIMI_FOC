/**
  **************************************************************************
  * @file     tmr1_pwm.h
  * @brief    TMR1 三相互补 PWM 驱动（FOC 用）
  *
  *  PA8/9/10 = CH1/2/3，PB13/14/15 = CH1N/2N/3N，全部 MUX1。
  **************************************************************************
  */

#ifndef __TMR1_PWM_H
#define __TMR1_PWM_H

#include "at32f435_437.h"

#define TMR1_CLK_HZ          288000000UL   /* TMR1 计数时钟 */
#define TMR1_PWM_FREQ_HZ     10000UL       /* PWM 频率 */
#define TMR1_PWM_ARR         ((TMR1_CLK_HZ / (2UL * TMR1_PWM_FREQ_HZ)) - 1UL)   /* 14399 */

#define TMR1_DEADTIME_DTC    100UL         /* DTC × 3.47ns ≈ 347ns */

#define TMR1_CH_U             1
#define TMR1_CH_V             2
#define TMR1_CH_W             3

void tmr1_pwm_init(void);
void tmr1_pwm_set_ccr(uint8_t ch, uint16_t ccr);

#endif /* __TMR1_PWM_H */
