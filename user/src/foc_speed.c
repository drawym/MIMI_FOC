/**
  ******************************************************************************
  * @file    foc_speed.c
  * @brief   FOC_Model（速度环 + 电流环）的硬件胶水层
  *
  * 负责四件事：喂电流/角度/转速、角度零位标定、调模型 step、写三相 CCR。
  ******************************************************************************
  */

#include "foc_speed.h"
#include "FOC_Model.h"
#include "angle_adc.h"
#include "tmr1_pwm.h"

#include <math.h>

#define V_BUS_VOLT          12.0f     /* 母线电压 V */
#define MA_TO_A             0.001f    /* mA -> A */

/* 模型 Motor_state 的观测值 */
#define MS_IDLE             1.0f
#define MS_ALIGN            2.0f
#define MS_IF_RUN           3.0f

/* 零位标定：Align 段跳过前 150 拍（转子还在摆），I/f 段累计 2000 拍定方向 */
#define CAL_ALIGN_SKIP      150U
#define CAL_IF_SAMPLES      2000U

/* 极性补偿：标定后闭环反转或没力时改成 180.0f */
#define ENC_OFFSET_EXTRA_DEG  0.0f

static float    s_cal_cs;      /* Align 段 Σcos(θm) */
static float    s_cal_sn;      /* Align 段 Σsin(θm) */
static uint16_t s_cal_n;       /* Align 段有效样本数 */
static uint16_t s_cal_raw;     /* Align 段总拍数 */
static float    s_cal_prev;    /* 上一拍 θm */
static uint8_t  s_cal_have;    /* θm 基准是否已建立 */
static float    s_dir_sum;     /* I/f 段 ΣΔθm */
static uint16_t s_cal_if;      /* I/f 段已累计拍数 */
static uint8_t  s_cal_done;    /* 标定完成 */

/* 把角度折到 [-pi, pi] */
static float wrap_pi(float x)
{
    const float pi = 3.14159265f;

    while (x >  pi) { x -= 2.0f * pi; }
    while (x < -pi) { x += 2.0f * pi; }

    return x;
}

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

static void calib_reset(void)
{
    s_cal_cs   = 0.0f;
    s_cal_sn   = 0.0f;
    s_cal_n    = 0U;
    s_cal_raw  = 0U;
    s_cal_prev = 0.0f;
    s_cal_have = 0U;
    s_dir_sum  = 0.0f;
    s_cal_if   = 0U;
    s_cal_done = 0U;
}

/* 编码器零位/方向标定：Align 段取 θm 平均，I/f 段看增量符号定方向 */
static void calib_step(void)
{
    float thm;
    uint8_t st = (uint8_t)Motor_state;

    if (s_cal_done != 0U)
    {
        return;
    }

    if (st == (uint8_t)MS_ALIGN)
    {
        s_cal_raw++;
        if (s_cal_raw > CAL_ALIGN_SKIP)
        {
            thm       = angle_adc_get_theta_e_raw();
            s_cal_cs += cosf(thm);
            s_cal_sn += sinf(thm);
            s_cal_n++;
        }
        s_cal_have = 0U;
    }
    else if ((st == (uint8_t)MS_IF_RUN) && (s_cal_n > 0U) && (s_cal_if < CAL_IF_SAMPLES))
    {
        thm = angle_adc_get_theta_e_raw();
        if (s_cal_have != 0U)
        {
            s_dir_sum += wrap_pi(thm - s_cal_prev);
        }
        s_cal_prev = thm;
        s_cal_have = 1U;

        s_cal_if++;
        if (s_cal_if >= CAL_IF_SAMPLES)
        {
            float dir         = (s_dir_sum < 0.0f) ? -1.0f : 1.0f;
            float align_angle = atan2f(s_cal_sn, s_cal_cs);

            angle_adc_set_elec_dir(dir);
            angle_adc_set_elec_offset(-dir * align_angle + ENC_OFFSET_EXTRA_DEG * 0.01745329f);
            s_cal_done = 1U;
        }
    }
}

/* 初始化：清模型状态机、积分器、标定累计器 */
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

    calib_reset();
    angle_adc_speed_reset();       /* 测速基准清零，重启后不会带上一轮的残留 */

    rtU.ia            = 0.0f;
    rtU.ib            = 0.0f;
    rtU.ic            = 0.0f;
    rtU.v_bus         = V_BUS_VOLT;
    rtU.Motor_OnOff   = 0.0f;
    rtU.SpeedRef      = 0.0f;
    rtU.Encoder_Theta = 0.0f;
    rtU.SpeedFd_in    = 0.0f;
}

/* 启动：置使能，模型自己走 Align(0.3s) -> I/f(1.7s) -> 闭环 */
void foc_speed_start(float target_rpm)
{
    foc_speed_init();

    rtU.SpeedRef    = target_rpm;
    rtU.Motor_OnOff = 1.0f;
}

/* 10kHz 步进：喂物理量 -> 跑模型 -> 标定 -> 写 CCR */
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

    calib_step();

    tmr1_pwm_set_ccr(TMR1_CH_U, ccr_from_model(rtY.tABC[0]));
    tmr1_pwm_set_ccr(TMR1_CH_V, ccr_from_model(rtY.tABC[1]));
    tmr1_pwm_set_ccr(TMR1_CH_W, ccr_from_model(rtY.tABC[2]));
}
