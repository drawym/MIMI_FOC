/**
  ******************************************************************************
  * @file    foc_speed.c
  * @brief   Simulink 模型 FOC_Model（速度环 + 电流环）与硬件的胶水层
  *
  *  分工：
  *      user/foc/FOC_Model.c  —— 自动生成的算法本体（Clark/Park/双PI/SVPWM/状态机）
  *      本文件               —— 只做三件事：喂输入、调 step、写 CCR
  *
  *  为什么要有这一层：
  *      模型输入是物理量（A / V / rad / rpm），硬件这边是码值 / 毫安，
  *      单位换算集中在这里；以后换采样电阻、换母线电压只改本文件，
  *      不用碰生成代码。
  *
  *  模型接口（FOC_Model.h）：
  *      rtU.ia/ib/ic      三相电流  [A]
  *      rtU.v_bus         母线电压  [V]
  *      rtU.Motor_OnOff   使能      [0/1]
  *      rtU.SpeedRef      目标转速  [rpm]
  *      rtU.Encoder_Theta 电角度    [rad, 0~2pi]
  *      rtU.SpeedFd_in    速度反馈  [rpm]
  *      rtY.tABC[3]       三相比较值[计数，14400 = 一个 PWM 周期]
  ******************************************************************************
  */

#include "foc_speed.h"
#include "FOC_Model.h"
#include "as5600.h"
#include "tmr1_pwm.h"

/* ---- 硬件相关常量 ---- */
#define V_BUS_VOLT      12.0f      /* 母线电压 V（喂给模型做电压归一化） */
#define MA_TO_A         0.001f     /* curr_adc_get_amp() 返回 mA，模型要 A */

/* 模型状态机枚举（与 FOC_Model.c 里的 #define 一致） */
#define FOC_STATE_RUNSTAGE      ((uint8_t)3U)

/**
  * @brief  初始化模型：清零输入与状态
  */
void foc_speed_init(void)
{
    FOC_Model_initialize();        /* 生成代码的初始化：状态机、积分器、角度 */

    rtU.ia            = 0.0f;
    rtU.ib            = 0.0f;
    rtU.ic            = 0.0f;
    rtU.v_bus         = V_BUS_VOLT;
    rtU.Motor_OnOff   = 0.0f;
    rtU.SpeedRef      = 0.0f;
    rtU.Encoder_Theta = 0.0f;
    rtU.SpeedFd_in    = 0.0f;
}

/**
  * @brief  启动闭环
  * @note   这里的关键是【强制跳过预定位】：
  *         模型默认 Motor_OnOff 0→1 会先进 AlignStage 锁轴再走，
  *         但我们有绝对式编码器，上电就知道转子在哪，对齐是多余的，
  *         而且锁轴会在机构上顶一下。所以直接把 Chart 置 RunStage。
  */
void foc_speed_start(float target_rpm)
{
    foc_speed_init();              /* 重新清一遍，避免带上次残留 */

    rtU.SpeedRef    = target_rpm;
    rtU.Motor_OnOff = 1.0f;

    /* 跳过预定位：Chart 已激活 + 状态 = RunStage */
    rtDW.is_active_c3_FOC_Model = 1U;
    rtDW.is_c3_FOC_Model        = FOC_STATE_RUNSTAGE;
    Motor_state                 = 3.0f;   /* 3 = RunStage，仅用于观测 */
}

/**
  * @brief  停机：模型侧置 0（CCR 由调用者回零矢量）
  */
void foc_speed_stop(void)
{
    rtU.Motor_OnOff = 0.0f;
    rtU.SpeedRef    = 0.0f;
}

/**
  * @brief  10kHz 步进：喂物理量 → 跑模型 → 写 CCR
  */
void foc_speed_step(int16_t iu_ma, int16_t iv_ma, int16_t iw_ma)
{
    /* ---- 1. 电流：mA -> A ---- */
    rtU.ia = (float)iu_ma * MA_TO_A;
    rtU.ib = (float)iv_ma * MA_TO_A;
    rtU.ic = (float)iw_ma * MA_TO_A;

    /* ---- 2. 母线电压与使能 ---- */
    rtU.v_bus       = V_BUS_VOLT;
    rtU.Motor_OnOff = 1.0f;

    /* ---- 3. 编码器：电角度（rad）与转速（rpm） ----
     * 角度由 as5600 在 1ms 线程里刷新（10ms 更新在 1500rpm 下相位差 60°+，
     * 仿真里会直接掉速/失步），这里只取最近一次的值。 */
    rtU.Encoder_Theta = as5600_get_theta_e();
    rtU.SpeedFd_in    = as5600_get_speed_rpm();

    /* ---- 4. 跑模型（内部：电流环 10kHz，速度环 1kHz） ---- */
    FOC_Model_step();

    /* ---- 5. 输出三相比较值（模型已按 14400 计数域算好，内部限幅） ---- */
    tmr1_pwm_set_ccr(TMR1_CH_U, (uint16_t)rtY.tABC[0]);
    tmr1_pwm_set_ccr(TMR1_CH_V, (uint16_t)rtY.tABC[1]);
    tmr1_pwm_set_ccr(TMR1_CH_W, (uint16_t)rtY.tABC[2]);
}
