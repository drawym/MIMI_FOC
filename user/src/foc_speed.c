/**
  ******************************************************************************
  * @file    foc_speed.c
  * @brief   FOC_Model（速度环 + 电流环）与硬件之间的胶水层
  *
  * 只做三件事：把硬件采到的电流/角度/转速喂进模型、跑一拍模型、
  * 把模型的占空比输出写进三路 CCR。
  *
  * 这是唯一直接调用 FOC_Model 接口的文件。以后重新从 Simulink 生成代码，
  * 只要这里的端口名/结构体名对得上，其它模块一行都不用动。
  ******************************************************************************
  */

#include "foc_speed.h"
#include "FOC_Model.h"
#include "angle_adc.h"
#include "tmr1_pwm.h"

#if (FOC_CAL_PRINT != 0)
#include <rtthread.h>
#endif

#define V_BUS_VOLT          12.0f     /* 母线电压 V */
#define MA_TO_A             0.001f    /* mA -> A */

/* 模型 Motor_state 的观测值 */
#define MS_IDLE             1.0f
#define MS_ALIGN            2.0f
#define MS_IF_RUN           3.0f

#if (FOC_CAL_PRINT != 0)
static uint8_t  s_print_done = 0U;    /* 已经打印过离开 Align 时的标定提示 */
static float    s_align_thm  = 0.0f;  /* Align 段最后一拍的实测电角度 rad */

#define CAL_ALIGN_PRINT_TICKS  1000U  /* Align 段每隔多少拍打印一次零偏：1000 x 100us = 100ms */
static uint16_t s_align_print_cnt = 0U;

/* 把弧度按 "整数.三位小数" 打印（rt_kprintf 不支持 %f），如 -4.102 */
static void cal_print_rad(float rad)
{
    int32_t mrad = (int32_t)(rad * 1000.0f);   /* 截断到 mrad，与旧 [CAL] 打印一致 */

    if (mrad < 0)
    {
        rt_kprintf("-%d.%03d", (int)(-mrad / 1000), (int)(-mrad % 1000));
    }
    else
    {
        rt_kprintf("%d.%03d", (int)(mrad / 1000), (int)(mrad % 1000));
    }
}
#endif

/* 模型比较值 -> CCR：钳到 0~ARR，防止负值被强转成满占空比 */
static uint16_t ccr_from_model(float v)
{
    if (v < 0.0f)
    {
        v = 0.0f;
    }
    if (v > (float)TMR1_PWM_ARR)
    {
        v = (float)TMR1_PWM_ARR;
    }

    return (uint16_t)v;
}

/* 初始化：清模型状态机、积分器，喂静态输入 */
void foc_speed_init(void)
{
    FOC_Model_initialize();

    /* Chart 状态与定时计数器复位，保证下次从 IDLE 重新走时序 */
    rtDW.is_active_c3_FOC_Model = 0U;
    rtDW.is_c3_FOC_Model        = 0U;
    rtDW.temporalCounter_i1     = 0U;

    rtDW.SpeedReset                = 1.0;
    rtDW.Integrator_PrevResetState = 0;

    /* SwitchCase 输出锁存清零，避免停机再启动时残留上一轮的给定 */
    Motor_state                 = MS_IDLE;
    rtDW.Merge                  = 0.0f;
    rtDW.Merge1                 = 0.0f;
    rtDW.Merge2                 = 0.0f;
    rtDW.Saturation             = 0.0f;

    /* I/f 段两个积分器（虚拟速度、虚拟角度）清零 */
    rtDW.DiscreteTimeIntegrator_DSTATE  = 0.0;
    rtDW.DiscreteTimeIntegrator1_DSTATE = 0.0;

    /* 电流环 / 速度环积分器清零，停机再启动不带上一轮 */
    rtDW.Integrator_DSTATE   = 0.0f;
    rtDW.Integrator_DSTATE_b = 0.0f;
    rtDW.Integrator_DSTATE_h = 0.0f;

    angle_adc_speed_reset();       /* 测速基准清零，重启后不会带上一轮的残留 */

    rtU.ia            = 0.0f;
    rtU.ib            = 0.0f;
    rtU.ic            = 0.0f;
    rtU.v_bus         = V_BUS_VOLT;
    rtU.Motor_OnOff   = 0.0f;
    rtU.SpeedRef      = 0.0f;
    rtU.Encoder_Theta = 0.0f;
    rtU.SpeedFd_in    = 0.0f;

#if (FOC_CAL_PRINT != 0)
    s_print_done = 0U;
    s_align_thm  = 0.0f;
    s_align_print_cnt = 0U;
#endif
}

/* 启动：置使能，模型自己走 Align(0.8s) -> I/f(3.0s) -> 闭环 */
void foc_speed_start(float target_rpm)
{
    foc_speed_init();

    rtU.SpeedRef    = target_rpm;
    rtU.Motor_OnOff = 1.0f;
}

/* 10kHz 步进：喂物理量 -> 跑模型 -> 写 CCR */
void foc_speed_step(int16_t iu_ma, int16_t iv_ma, int16_t iw_ma)
{
    rtU.ia = (float)iu_ma * MA_TO_A;
    rtU.ib = (float)iv_ma * MA_TO_A;
    rtU.ic = (float)iw_ma * MA_TO_A;

    rtU.v_bus       = V_BUS_VOLT;
    rtU.Motor_OnOff = 1.0f;

    rtU.Encoder_Theta = angle_adc_get_theta_e();
    rtU.SpeedFd_in    = angle_adc_get_speed_rpm();

    FOC_Model_step();

#if (FOC_CAL_PRINT != 0)
    /* 标定辅助：Align 段一路记录"不带方向和零偏"的实测电角度，离开 Align 的那一拍打印一次。
     * Align 段模型把矢量锁在电角度 0，所以 DIR=+1 时 OFFSET = -thm，DIR=-1 时 OFFSET = +thm。
     * 打印单位 mrad，填宏 ANGLE_ELEC_OFFSET_RAD（rad）前要 ÷1000。 */
    if (Motor_state < MS_IF_RUN)
    {
        s_align_thm = angle_adc_get_theta_e_raw();
    }

    /* Align(定位)段内：每 100ms 打印一次当前电角度零偏（不带方向和零偏的实测电角度） */
    if (Motor_state == MS_ALIGN)
    {
        if (s_align_print_cnt == 0U)
        {
            float thm = angle_adc_get_theta_e_raw();

            rt_kprintf("[ALIGN] thm=%dmrad (", (int)(thm * 1000.0f));
            cal_print_rad(thm);
            rt_kprintf("rad) | OFFSET: DIR=+1 -> %dmrad (", (int)(-thm * 1000.0f));
            cal_print_rad(-thm);
            rt_kprintf("rad) | DIR=-1 -> %dmrad (", (int)(thm * 1000.0f));
            cal_print_rad(thm);
            rt_kprintf("rad)\n");
        }

        s_align_print_cnt++;
        if (s_align_print_cnt >= CAL_ALIGN_PRINT_TICKS)
        {
            s_align_print_cnt = 0U;
        }
    }
    if ((Motor_state >= MS_IF_RUN) && (s_print_done == 0U))
    {
        s_print_done = 1U;
        rt_kprintf("[CAL] thm=%dmrad | DIR=+1 -> OFFSET=%dmrad | DIR=-1 -> OFFSET=%dmrad\n",
                   (int)( s_align_thm * 1000.0f),
                   (int)(-s_align_thm * 1000.0f),
                   (int)( s_align_thm * 1000.0f));
    }
#endif

    tmr1_pwm_set_ccr(TMR1_CH_U, ccr_from_model(rtY.tABC[0]));
    tmr1_pwm_set_ccr(TMR1_CH_V, ccr_from_model(rtY.tABC[1]));
    tmr1_pwm_set_ccr(TMR1_CH_W, ccr_from_model(rtY.tABC[2]));
}
