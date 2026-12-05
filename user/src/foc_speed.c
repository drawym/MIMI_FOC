/**
  ******************************************************************************
  * @file    foc_speed.c
  * @brief   Simulink 模型 FOC_Model（速度环 + 电流环）与硬件的胶水层
  *
  *  分工：
  *      user/foc/FOC_Model.c  —— 自动生成的算法本体（Clark/Park/双PI/SVPWM/状态机）
  *      本文件               —— 只做四件事：喂输入、跑标定、调 step、写 CCR
  *
  *  为什么要有这一层：
  *      模型输入是物理量（A / V / rad / rpm），硬件这边是码值 / 毫安，
  *      单位换算集中在这里；以后换采样电阻、换母线电压只改本文件，
  *      不用碰生成代码。
  *
  *  起动时序（与仿真完全一致，由模型内部 Chart 自己走，本文件不干预）：
  *      ① IDLE        全零，等待 Motor_OnOff=1
  *      ② AlignStage  id=1A、θ=0，把转子锁到电角度 0   3000 tick = 0.3 s
  *      ③ RunStage    I/f 强拖：电流闭环 iq=0.3A，角度自积分  17000 tick = 1.7 s
  *      ④ RunStage1   双闭环：θ 换编码器角，iq 交给速度环
  *      合计 2.0 s 进入闭环。
  *
  *  模型接口（FOC_Model.h）：
  *      rtU.ia/ib/ic      三相电流  [A]
  *      rtU.v_bus         母线电压  [V]
  *      rtU.Motor_OnOff   使能      [0/1]
  *      rtU.SpeedRef      目标转速  [rpm]
  *      rtU.Encoder_Theta 电角度    [rad, 0~2pi]
  *      rtU.SpeedFd_in    速度反馈  [rpm]
  *      rtY.tABC[3]       三相比较值[计数，14400 = 一个 PWM 周期]
  *      Motor_state       状态观测  [1=IDLE 2=Align 3=I/f 4=闭环]
  ******************************************************************************
  */

#include "foc_speed.h"
#include "FOC_Model.h"
#include "as5600.h"
#include "tmr1_pwm.h"
#include "SEGGER_RTT.h"

#include <math.h>

/* ---- 硬件相关常量 ---- */
#define V_BUS_VOLT      12.0f      /* 母线电压 V（喂给模型做电压归一化） */
#define MA_TO_A         0.001f     /* curr_adc_get_amp() 返回 mA，模型要 A */

/* Motor_state 观测值（模型 Chart 每个分支赋的值，不是 Chart 内部状态号） */
#define MS_IDLE         1.0f
#define MS_ALIGN        2.0f
#define MS_IF_RUN       3.0f
#define MS_CLOSED       4.0f

/* ---- 编码器零位标定参数 ----
 * 借模型自己的 Align 段做零位：那时 id=1A、θ=0，转子被强行锁在电角度 0°，
 * 此刻读到的编码器角就是"电角度 0 点对应的编码器读数"，即零偏。
 *
 * 方向和 VF 方案一样靠增量符号判：I/f 段转子在正转，θm 单调增就是 +1。 */
#define CAL_ALIGN_SKIP   150U      /* Align 段前 150 拍（15ms）转子还在摆，不采 */
#define CAL_IF_SAMPLES  2000U      /* I/f 段累计 2000 拍（0.2s）后定方向并落库 */

/* 极性微调：磁极 N/S 与模型 d 轴的正方向可能差 180°（物理上两种都"对齐"），
 * 若标定后闭环出现"反转 / 没力"，把这里改成 180.0f 再烧一次。 */
#define ENC_OFFSET_EXTRA_DEG  0.0f

static float    s_cal_cs;          /* Align 段 Σcos(θm) */
static float    s_cal_sn;          /* Align 段 Σsin(θm) */
static uint16_t s_cal_n;           /* Align 段有效样本数 */
static uint16_t s_cal_raw;         /* Align 段总拍数 */
static float    s_cal_prev;        /* 上一拍 θm */
static uint8_t  s_cal_have;        /* θm 基准是否已建立 */
static float    s_dir_sum;         /* I/f 段 ΣΔθm，判方向 */
static uint16_t s_cal_if;          /* I/f 段已累计拍数 */
static uint8_t  s_cal_done;        /* 标定完成标志 */

/**
  * @brief  模型比较值 -> 定时器 CCR，带上下限钳位
  *
  * 为什么必须钳：模型输出是 float，可能 < 0。若直接 (uint16_t) 强转，
  * 负值会变成一个 6 万多的大数；tmr1_pwm_set_ccr 只有上限钳位，
  * 于是这个"本该 0% 的相"被钳成 100% —— 上下桥臂直通，瞬间过流。
  *
  * 什么时候会出负值：ud、uq 各自限幅 ±6.235V，但没做矢量圆限幅，
  * 两者同时打满时矢量幅值 8.82V > v_bus/√3 = 6.93V，占空比越界。
  */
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

/* 把角度折到 [-pi, pi] */
static float wrap_pi(float x)
{
    const float pi = 3.14159265f;

    while (x >  pi) { x -= 2.0f * pi; }
    while (x < -pi) { x += 2.0f * pi; }

    return x;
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

/**
  * @brief  编码器零位/方向标定，每拍调用（10kHz）
  * @note   Align 段（Motor_state=2）取 θm 圆平均；
  *         I/f 段（Motor_state=3）取增量符号定方向，累计够样本后一次落库。
  *         I/f 段本身用虚拟角，编码器角不参与控制，所以这里晚一点落库也无害，
  *         但必须在切闭环（Motor_state=4）之前完成。
  */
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
        /* ---- Align 段：转子被锁在电角度 0°，统计 θm ---- */
        s_cal_raw++;
        if (s_cal_raw > CAL_ALIGN_SKIP)
        {
            thm         = as5600_get_theta_e_raw();
            s_cal_cs   += cosf(thm);
            s_cal_sn   += sinf(thm);
            s_cal_n++;
        }
        s_cal_have = 0U;      /* I/f 段重新建立基准 */
    }
    else if ((st == (uint8_t)MS_IF_RUN) && (s_cal_n > 0U) && (s_cal_if < CAL_IF_SAMPLES))
    {
        /* ---- I/f 段：只看 θm 增量符号，判方向 ---- */
        thm = as5600_get_theta_e_raw();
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
            float offset_rad  = -dir * align_angle + ENC_OFFSET_EXTRA_DEG * 0.01745329f;

            as5600_set_elec_dir(dir);
            as5600_set_elec_offset(offset_rad);
            s_cal_done = 1U;

            /* RTT 不支持 %f：角度按 0.1°、样本数按个打印 */
            SEGGER_RTT_printf(0, "[CAL] dir=%d off=%d(0.1deg) n=%u dsum=%d\n",
                              (int)dir,
                              (int)(offset_rad * 572.9578f),
                              (unsigned)s_cal_n,
                              (int)(s_dir_sum * 572.9578f));
        }
    }
}

/**
  * @brief  初始化模型：清零输入与状态
  */
void foc_speed_init(void)
{
    FOC_Model_initialize();        /* 生成代码的初始化：积分器、角度 */

    /* ---- 复位 Chart ----
     * initialize() 不清 is_active / 状态号 / 定时计数器（它们是静态零初值，
     * 只在第一次上电时是 0）。停机后再启动如果不清，会带着上次的状态
     * 直接从 RunStage1 开始，2 秒强拖就没了。
     * 置 0 后第一拍会走 "is_active==0 -> 置 1、状态=IDLE" 分支，
     * 下一拍看到 Motor_OnOff=1 才进 Align，时序与仿真上电完全一致。 */
    rtDW.is_active_c3_FOC_Model = 0U;
    rtDW.is_c3_FOC_Model        = 0U;
    rtDW.temporalCounter_i1     = 0U;

    /* IDLE 分支会把 SpeedReset 置 1，这里同步一份，避免积分器在预热阶段
     * 拿到上一次的 0 而开始积分（模型下一拍就会自己纠正）。
     * 全离散版本里 SpeedReset 直接进积分器判断，不再经过 UnitDelay，
     * 所以不用管 UnitDelay 那一级。 */
    rtDW.SpeedReset                = 1.0;
    rtDW.Integrator_PrevResetState = 0;

    /* ---- 清 SwitchCase 的输出锁存 ----
     * Motor_state 在第一拍之前是 0，SwitchCase 找不到对应分支，rtAction=-1，
     * 三个 Merge 都【不】被赋值、保持上一次运行的值。若不清，停机再启动的
     * 头 100us 会输出上一轮闭环的 iq 给定（约 0.28A），静止时顶一下。
     * 第一次上电是零初值所以看不出来，第二次启动才会暴露。 */
    Motor_state                 = MS_IDLE;
    rtDW.Merge                  = 0.0f;
    rtDW.Merge1                 = 0.0f;
    rtDW.Merge2                 = 0.0f;
    rtDW.Saturation             = 0.0f;

    /* ---- 清 I/f 段两个积分器的状态 ----
     * 模型自己在 Motor_state==3 的上升沿会清（见 FOC_Model.c 里
     * "DiscreteTimeIntegrator_PrevRese <= 0" 那个判断），这里再清一次是双保险：
     * initialize() 并不管这两个 DSTATE，停机时若有残留，靠这里兜住。
     *   DiscreteTimeIntegrator_DSTATE  = 虚拟速度（elec rad/s）
     *   DiscreteTimeIntegrator1_DSTATE = 虚拟角度（rad），送 mod 2pi 后当 theta_fd */
    rtDW.DiscreteTimeIntegrator_DSTATE  = 0.0;
    rtDW.DiscreteTimeIntegrator1_DSTATE = 0.0;

    calib_reset();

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
  * @brief  启动：交给模型自己走 Align -> I/f -> 闭环
  * @param  target_rpm 闭环后的目标机械转速（rpm）
  * @note   这里【不】跳状态。跳状态虽然快 2 秒，但会绕掉两个必要动作：
  *         ① Align 段的锁轴——它正是编码器零位标定的取样窗口；
  *         ② RunStage1 的 entry 动作（SpeedReset=0），漏了会让速度环
  *            积分器每拍被重载成固定值，表现为"能转但跟不上给定"。
  */
void foc_speed_start(float target_rpm)
{
    foc_speed_init();              /* 清状态机、积分器、标定累计器 */

    rtU.SpeedRef    = target_rpm;
    rtU.Motor_OnOff = 1.0f;        /* 这一脚踢下去，Chart 才会 IDLE -> Align */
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
  * @brief  当前处于哪个起动阶段（仅用于观测/调试）
  * @retval 1=IDLE 2=Align 3=I/f 强拖 4=闭环
  */
uint8_t foc_speed_get_state(void)
{
    return (uint8_t)Motor_state;
}

/**
  * @brief  10kHz 步进：喂物理量 → 跑模型 → 标定 → 写 CCR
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
     * 仿真里会直接掉速/失步），这里只取最近一次的值。
     * 注意：零偏在标定完成前是旧值（默认 0），但 Align 与 I/f 段都不使用
     * 编码器角（Align 用 θ=0，I/f 用虚拟积分角），所以不影响起动。 */
    rtU.Encoder_Theta = as5600_get_theta_e();
    rtU.SpeedFd_in    = as5600_get_speed_rpm();

    /* ---- 4. 跑模型（内部：电流环 10kHz，速度环 1kHz） ---- */
    FOC_Model_step();

    /* ---- 5. 零位标定：靠模型自己的 Align / I/f 段，跑完模型再采 ---- */
    calib_step();

    /* ---- 6. 输出三相比较值 ----
     * 模型按 14400 计数域算好，但内部【没有】对最终占空比钳位，
     * 必须经 ccr_from_model 落地到 0 ~ ARR。 */
    tmr1_pwm_set_ccr(TMR1_CH_U, ccr_from_model(rtY.tABC[0]));
    tmr1_pwm_set_ccr(TMR1_CH_V, ccr_from_model(rtY.tABC[1]));
    tmr1_pwm_set_ccr(TMR1_CH_W, ccr_from_model(rtY.tABC[2]));
}
