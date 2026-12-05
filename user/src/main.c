#include <rtthread.h>
#include "SEGGER_RTT.h"
#include "tmr1_pwm.h"
#include "app_key_rtos.h"   /* 按键：app_key_begin / watcher_init / on / pump */
#include "curr_adc.h"       /* 三相电流中点采样：PC0/1/2 → ADC1_IN10/11/12 */
#include "usart_log.h"      /* 调试串口：UART4（PH2=RX / PH3=TX） */
#include "foc_scope.h"      /* 电流示波：中断直接写 RTT 通道 1（J-Scope） */
#include "foc_speed.h"      /* Simulink 生成的速度环+电流环（FOC_Model）+ 胶水层 */
#include "vf_start.h"       /* V/F 开环启动：预定位 + 10s 升频，跑完再切闭环 */
#include "as5600.h"         /* 磁编码器：I2C（PA0/PA1 软件模拟），读角度与转速 */
#include "iic.h"            /* I2C 总线：软件模拟 + 地址扫描（接线诊断用） */
#include "at32f435_437.h"
#include <string.h>         /* memset：停机时清零模型状态 */
#include <math.h>           /* cosf/sinf/atan2f/sqrtf：编码器零偏标定 */


/* 50% 占空比对应的 CCR（零矢量：三相等电位，电机无电流） */
#define CCR_50          ((uint16_t)((TMR1_PWM_ARR + 1U) / 2U))   /* 7200 */
/* ---------------------------------------------------------------------------
 * 母线电压（V）：喂给模型的 v_bus 输入
 * ------------------------------------------------------------------------- */
#define V_BUS_VOLT          12.0f



static volatile uint8_t s_motor_run = 0;   /* 0=停止  1=运行（按键线程写、中点中断读） */

/* ===== 运行阶段 =====
 * 启动流程刻意分成两段，而不是让 currloop0 自己从静止拖：
 *   VF：电压开环，鲁棒性高，负责把转子从静止拖到目标转速；
 *   闭环：电流环接手，此时反电动势已经建立，电流环容易稳住。
 * 这样避开了 I/F 从静止启动时"电流环带宽不够、磁场畸变、转子乱晃"的问题。 */
#define RUN_PHASE_STOP      0U   /* 停止 */
#define RUN_PHASE_VF        1U   /* V/F 开环强拖（10.5 秒，保底方案） */
#define RUN_PHASE_CLOSED    2U   /* 模型自跑：Align -> I/f -> 闭环（2.0 秒） */

/* ===== 启动方式选择 =====
 * 0 = 模型自带状态机（与 Simulink 仿真完全一致，当前使用）
 *     Chart 内部走 4 段：
 *       IDLE -> AlignStage(id=1A 锁轴, 0.3s) -> RunStage(I/f 电流闭环强拖, 1.7s)
 *            -> RunStage1(双闭环)
 *     2.0 s 后自动进闭环，全程由 FOC_Model 内部定时器驱动，上层不干预。
 *     编码器零位标定借 Align 段完成（此时转子被锁在电角度 0°）。
 * 1 = V/F 电压开环（vf_start.c，10.5 秒）
 *     不依赖电流环，最鲁棒；但电流随负载漂移、带载易失步，且比模型方案慢 5 倍。
 *     留作"电流环还没调好"时的保底手段。 */
#define START_MODE_USE_VF    0

static volatile uint8_t s_run_phase = RUN_PHASE_STOP;


/* ===== 启动诊断打点（排查卡死用，定位后可以整段删掉） =====
 * 走 RTT 通道 0 而不是串口 —— 万一卡在 USART_LOG 上，打点照样能出来。
 * 上电后连 J-Link，用 RTT Viewer 看 [BOOT]n 停在几号：
 *   [BOOT]n 打出来了、[BOOT]n+1 没出来 → 卡在第 n 号之后那一段里。
 * 只支持 %d/%u/%s/%x，不支持 %f。 */
#define BOOT_MARK(n)   SEGGER_RTT_printf(0, "[BOOT]%d\n", (int)(n))

/* 中点中断进入次数：主循环打印它，用来判断"中断到底有没有在跑"*/
static volatile uint32_t s_foc_irq_cnt = 0U;

/* 上一次的起动阶段：用于在阶段切换时打一条 RTT（Align/I-f/闭环各一次） */
static volatile uint8_t s_last_phase = 0U;

/* 停机输出：三相 CCR 回 50% 零矢量（实现在下方，这里先声明供 foc_step 调用） */
static void motor_stop_output(void);


/* ============================================================================
 *  编码器零偏 / 方向自动标定（基于 VF 启动过程）
 *
 *  为什么必须标定：
 *      AS5600 装在电机尾部，它的"机械零点"和转子磁极 d 轴没有任何对应关系。
 *      直接把码值换成电角度喂给模型，电流矢量可能完全打在 d 轴上 —— 现象就是
 *      "电流很大、电机不转、一直啸叫"（正是之前遇到的现象）。
 *
 *  两个量要分开标，因为它们的物理来源不同：
 *    ① 零偏  —— 用 VF 的【预定位段】标：
 *         VF 预定位时把电压矢量固定在 θ=0 不动，转子会被磁场牢牢吸在 d 轴=0 处，
 *         此时没有旋转、没有负载角误差，读到的 θm 就是"0 点对应的码值"：
 *             零偏 = −dir × θm_align
 *        （在预定位段做算术平均，跳过最开始转子还在动的一小段）
 *
 *    ② 方向  —— 用 VF 的【升频段】标：
 *         预定位阶段转子不动，正转/反转算出来的角度是一样的，判不出方向。
 *         升频段转子跟着 θvf 正向旋转，只要看 θm 是递增还是递减即可：
 *             ΣΔθm > 0 → 方向 +1；  ΣΔθm < 0 → 方向 −1
 *
 *  这样标出来的零偏不受负载角影响，方向也不会判错。
 * ==========================================================================*/
#define ENC_CAL_SKIP        100U     /* 预定位段先跳过 100 拍（转子还在运动） */

/* 极性微调：磁极 N/S 与模型 d 轴的正方向可能差 180°（物理上两种都"对齐"），
 * 如果标定后闭环出现"反转 / 没力"，把这里改成 180.0f 再烧一次即可。 */
#define ENC_OFFSET_EXTRA_DEG  0.0f

static float    s_align_cs  = 0.0f;  /* 预定位段 θm 的 cos 累加 */
static float    s_align_sn  = 0.0f;  /* 预定位段 θm 的 sin 累加 */
static uint32_t s_align_n   = 0U;    /* 预定位段有效样本数 */
static uint32_t s_align_raw = 0U;    /* 预定位段总拍数（含跳过的） */

static float    s_prev_thm  = 0.0f;  /* 上一拍 θm，用于求增量 */
static uint8_t  s_have_prev = 0U;    /* θm 基准是否已建立 */
static float    s_dir_sum   = 0.0f;  /* 升频段 ΣΔθm，判方向用 */

static uint8_t  s_cal_div   = 0U;    /* 10 分频：1kHz 累计即可 */

/* 把角度折到 [-pi, pi] */
static float wrap_pi(float x)
{
    const float pi = 3.1415926f;

    while (x >  pi) { x -= 2.0f * pi; }
    while (x < -pi) { x += 2.0f * pi; }

    return x;
}

/* VF 期间每个控制周期调用（内部 10 分频到 1kHz） */
static void enc_calib_accumulate(void)
{
    float th_m  = as5600_get_theta_e_raw();   /* 编码器原生电角度（无零偏，方向 +1） */
    float th_vf = vf_start_get_theta();       /* VF 当前施加的电角度 */

    if (th_vf == 0.0f)
    {
        /* ---- 预定位段：转子被锁在 d 轴 0°，统计 θm 的平均值 ---- */
        s_align_raw++;
        if (s_align_raw > ENC_CAL_SKIP)
        {
            s_align_cs += cosf(th_m);
            s_align_sn += sinf(th_m);
            s_align_n++;
        }
        s_have_prev = 0U;   /* 升频段重新建立基准 */
    }
    else
    {
        /* ---- 升频段：只看 θm 的增量符号，用来判方向 ---- */
        if (s_have_prev != 0U)
        {
            s_dir_sum += wrap_pi(th_m - s_prev_thm);
        }
        s_prev_thm  = th_m;
        s_have_prev = 1U;
    }
}

/* VF 结束时调用：定方向 + 存零偏 */
static void enc_calib_finish(void)
{
    float dir = 1.0f;
    float align_angle = 0.0f;
    float offset_rad;

    if (s_align_n == 0U)
    {
        SEGGER_RTT_printf(0, "[CAL] no sample, keep default offset\n");
        return;
    }

    /* 方向：升频段 θm 递增 = +1，递减 = -1 */
    if (s_dir_sum < 0.0f)
    {
        dir = -1.0f;
    }

    /* 预定位段 θm 的圆平均 = 电角度 0 点对应的编码器读数 */
    align_angle = atan2f(s_align_sn, s_align_cs);

    /* 令 θe = θm×dir + offset 在 d 轴 0° 处等于 0；再加可能的 180° 极性补偿 */
    offset_rad = -dir * align_angle + ENC_OFFSET_EXTRA_DEG * 0.0174533f;

    as5600_set_elec_dir(dir);
    as5600_set_elec_offset(offset_rad);

    /* RTT 不支持 %f：角度按 0.1°、样本数按个打印 */
    SEGGER_RTT_printf(0, "[CAL] dir=%d off=%d(0.1deg) n=%u\n",
                      (int)dir,
                      (int)(offset_rad * 572.9578f),
                      (unsigned)s_align_n);
}


/* FOC 高频步进：挂在 TMR1 周期中点（顶点前 1 点），10kHz 执行。
 */
static void foc_step(void)
{
    int16_t current_u;   /* U 相电流 mA（正=流出桥臂） */
    int16_t current_v;   /* V 相电流 mA */
    int16_t current_w;   /* W 相电流 mA */
    uint8_t phase_now;   /* 当前起动阶段（仅用于切换打点） */

    s_foc_irq_cnt++;     /* 心跳：主循环读它判断中断是否在跑 */

    /* ---- 0. 停机分支 ----
     * 只在"从运行态切到停止"的这一拍做一次清理，不是每拍都清：
     *   - foc_speed_init()：清模型状态机、PI 积分器、内部状态
     *   - 复位 VF 阶段，下次启动重新走预定位
     * 不做的话，下次启动会带着上次的状态直接从 RunStage 开始。 */
    if (s_motor_run == 0U)
    {
        if (s_run_phase != RUN_PHASE_STOP)
        {
            foc_speed_init();
            vf_start_reset();
            s_run_phase = RUN_PHASE_STOP;
        }
        return;
    }

    /* ---- 1. 取三相电流 ----
     * 数据已经在 ADC1_2_3 中断的最开头读进 s_curr_raw 了（硬件触发那次转换），
     * 这里只做码值→mA 的换算，既不触发采样、也不忙等。
     * 采样动作本身发生在进入本函数之前，由 TMR1_CH4 硬件完成。 */
    current_u = curr_adc_get_amp(CURR_PHASE_U);
    current_v = curr_adc_get_amp(CURR_PHASE_V);
    current_w = curr_adc_get_amp(CURR_PHASE_W);

    /* RTT 示波：只存数不打印（printf 会把 100us 的控制周期打崩） */
    foc_scope_push(current_u, current_v, current_w);

    /* ---- 2. V/F 开环阶段：电压直接驱动，不经过电流环 ----
     * 这一段是"把转子从静止拖到目标转速"，用电压开环而不是电流闭环，
     * 因为开环不依赖反馈，转子跟得上就转，跟不上的时也不会被错误反馈带偏。 */
    if (s_run_phase == RUN_PHASE_VF)
    {
        vf_start_step();   /* 内部算角度、电压、SVPWM，直接写三相 CCR */

        /* 标定采样：每 10 拍（1kHz）累计一次 θm 与 θvf 的相位差 */
        if (++s_cal_div >= 10U)
        {
            s_cal_div = 0U;
            enc_calib_accumulate();
        }

        if (vf_start_finished() != 0U)
        {
            /* VF 跑完：先把零偏/方向标出来，再交棒给闭环。
             * VF 末端 7Hz 电频率 = 1 转/秒 = 60rpm，正好等于闭环目标，切换不跳变。 */
            enc_calib_finish();
            foc_speed_start(FOC_SPEED_CLOSED_RPM);
            s_run_phase = RUN_PHASE_CLOSED;
        }
        return;
    }

    /* ---- 3. 速度环 + 电流环（模型内部：电流 10kHz / 速度 1kHz） ----
     * 单位换算、编码器电角度/转速喂入、CCR 输出全在 foc_speed_step 里。 */
    foc_speed_step(current_u, current_v, current_w);

    /* ---- 4. 起动阶段打点：只在切换的那一拍打印（总共 3 次，不会拖慢中断）
     * 期望时序：Align 约 300ms -> I/f 约 2000ms -> CLOSED，与仿真一致。 */
    phase_now = foc_speed_get_state();
    if (phase_now != s_last_phase)
    {
        s_last_phase = phase_now;
        SEGGER_RTT_printf(0, "[FOC] phase=%d @ %ums\n",
                          (int)phase_now,
                          (unsigned)(s_foc_irq_cnt / 10U));
    }
}

/* 停止输出：三相 CCR 回到 50% 零矢量。
 * ⚠ 这不是"断开输出"，也不是"自由滑行"：
 *   三相同为 50% 时，U/V/W 三端在任何时刻都处在同一电位（同为 Vbus 或同为 GND），
 *   线电压恒为 0 → 静止时无电流、无转矩，是标准的待机零矢量；
 *   但等效于【三相绕组被短接】，转子若仍在惯性旋转，反电动势会驱动制动电流。
 *   若要真正自由滑行（高阻滑行），必须关主输出：tmr_output_enable(TMR1, FALSE)。
 * 停机时桥臂仍在 10kHz 开关，因此会有开关损耗与 10kHz 可听噪声，属正常现象。 */
static void motor_stop_output(void)
{
    tmr1_pwm_set_ccr(TMR1_CH_U, CCR_50);
    tmr1_pwm_set_ccr(TMR1_CH_V, CCR_50);
    tmr1_pwm_set_ccr(TMR1_CH_W, CCR_50);
}







/* ---------------- 线程 B 的回调 ---------------- */
static app_key_watcher_t event_a;
/* 线程 B 收到 KEY1 单击：启动电机 */
static void b_on_key1_click(app_key_id_t key, flex_button_event_t event)
{
    (void)key;
    (void)event;

#if (START_MODE_USE_VF != 0)
    vf_start_begin();            /* 复位 VF 角度和计时，从预定位开始 */
    s_run_phase = RUN_PHASE_VF;  /* 先进 VF 开环，跑完自动切闭环 */

    /* 复位标定累计器：每次启动都重新标一遍（换电机、改接线后也能自动跟上） */
    s_align_cs = 0.0f;  s_align_sn = 0.0f;
    s_align_n  = 0U;    s_align_raw = 0U;
    s_prev_thm = 0.0f;  s_have_prev = 0U;
    s_dir_sum  = 0.0f;  s_cal_div   = 0U;
#else
    /* 模型自带起动：只置使能，剩下交给 FOC_Model 内部的 Chart。
     * 时序（和仿真一模一样）：Align 0.3s -> I/f 强拖 1.7s -> 闭环。
     * 编码器零位也在 Align 段里由 foc_speed.c 自动标定，不用上层管。 */
    foc_speed_start(FOC_SPEED_CLOSED_RPM);
    s_run_phase = RUN_PHASE_CLOSED;   /* 含义：交给模型自跑，非"已闭环" */
#endif

    s_last_phase = 0U;           /* 让本次启动重新打全阶段切换 */
    s_motor_run = 1U;            /* 最后才放开运行标志，避免中断先跑一步 */

    SEGGER_RTT_printf(0, "start: model seq (Align 0.3s + I/f 1.7s -> closed) %.0frpm\n",
                      (double)FOC_SPEED_CLOSED_RPM);
}

/* 线程 B 收到 KEY2 单击：暂停电机（三相回零矢量） */
static void b_on_key2_click(app_key_id_t key, flex_button_event_t event)
{
    (void)key;
    (void)event;

    s_motor_run = 0U;            /* 先停运行标志，中断里就不会再写 CCR 了 */
    s_run_phase = RUN_PHASE_STOP;

    foc_speed_init();                 /* 清模型状态机 + 所有积分器 */
    vf_start_reset();                 /* 复位 VF 阶段 */

    motor_stop_output();
    SEGGER_RTT_printf(0, "motor_stop_output\n");
}

/* 线程 B：注册"KEY1 启动、KEY2 暂停"，然后非阻塞泵（直接用全局监听器 event_a） */
static void thread_key_entry(void *parameter)
{
    app_key_watcher_init(&event_a);
    app_key_on(&event_a, APP_KEY_1, FLEX_BTN_PRESS_CLICK, b_on_key1_click);
    app_key_on(&event_a, APP_KEY_2, FLEX_BTN_PRESS_CLICK, b_on_key2_click);

    while (1)
    {
        app_key_pump(&event_a, RT_WAITING_NO);
        rt_thread_mdelay(10);
    }
}

/* 编码器线程：1ms 读一次角度
 * 为什么不能还放在 10ms 主循环里：FOC 换相用的电角度必须新鲜。
 * 仿真实测：角度 10ms 更新时电机根本转不起来（iq 直接饱和）；
 *           1ms 时 1500rpm 已有 63° 相位滞后，60rpm 只有 2.5°，够用。
 * 速度仍在模块内部 10 分频（10ms 算一次），见 as5600.c 的 AS5600_SPEED_DECIM。 */
static void thread_enc_entry(void *parameter)
{
    (void)parameter;

    while (1)
    {
        as5600_update();           /* 读角度 + （每 10 次）算一次速度 */
        rt_thread_mdelay(1);
    }
}









/* ############################################################################
 * #  三、main：初始化 + 创建线程 A/B + 主循环打印                             #
 * ##########################################################################*/

int main(void)
{
    /* ---- 0. 调试串口：UART4（PH2=RX / PH3=TX），115200-8-N-1 ---- */
    usart_log_init(USART_LOG_DEFAULT_BAUD);
    BOOT_MARK(1);   /* 卡在这里之后 → usart_log_init 本身有问题 */

    /* ---- 1. PWM 初始化（10kHz；三相 CCR 初始 50%，零矢量，安全） ---- */
    tmr1_pwm_init();
    BOOT_MARK(2);   /* 到这里说明 PWM 起来了，10kHz 中断已在跑 */


    /* ----  三相电流采样初始化：PC0/1/2 → ADC1_IN10/11/12 ---- */
    curr_adc_init();
    /* 自检结果直接打出来：0=注入组本身没转起来，1=ADC 正常（问题在 CH4 触发） */
    SEGGER_RTT_printf(0, "[ADC] selftest=%d\n", (int)curr_adc_get_self_test());
    BOOT_MARK(3);



    /* ---- 2. 速度环+电流环模型初始化 ----
     * foc_speed_init() 内部调用 FOC_Model_initialize()：把状态机、PI 积分器、
     * 内部状态全部清零，并把 rtU 输入置 0（电机不转）。
     * 参数（CurrKp/CurrKi/spd_kp/spd_ki/极对数）在 user/foc/FOC_Model.c 顶部的
     * CurrKPKI / spd_kpki / motor 三个结构体里，改参数去那里改。 */
    foc_speed_init();
    BOOT_MARK(4);

    /* ---- 3. 注册 FOC 步进（由 ADC 转换完成中断驱动） ----
     * 整条链路全靠硬件串起来：
     *   TMR1 计数到 ARR-1 → CH4 比较事件 → ADC 注入组自动转换 3 通道
     *   → 转换完成置 PCCE → 进 ADC1_2_3_IRQHandler（读数据）
     *   → 调用本回调 foc_step（算 Clark/Park/PI/SVPWM→写 CCR）
     * CPU 既不触发、也不等待，ADC 不工作时中断根本不来，不会死锁。 */
    curr_adc_set_done_callback(foc_step);
    BOOT_MARK(5);   /* 到这里 FOC 回调已挂上，之后每次 ADC 转换完成都会进来 */


    /* ---- 3.51 零点标定（必须在电机静止时做） ----
     * 此刻 PWM 已是三相 50% 零矢量、电机未启动，采样电阻上无相电流，
     * 读到的码值就是"零电流"的真实零点（含 INA181 失调 + 分压电阻误差）。
     * 标定后 curr_adc_get_amp() 直接减这个实测值，替代标称的 1.65V(2048)，
     * 把 ±20~50mA 的直流偏差压到 ±1 码（约 8mA），三相和才真正收敛到 0。
     * ⚠ 标定期间电机不能转，否则会把"正在转时的读数"当成零点写进去。 */
    if (curr_adc_calibrate() != 0U)
    {
        USART_LOG("I calib OK: U=%u V=%u W=%u code (nominal 2048)\r\n",
                  (unsigned)curr_adc_get_offset_code(CURR_PHASE_U),
                  (unsigned)curr_adc_get_offset_code(CURR_PHASE_V),
                  (unsigned)curr_adc_get_offset_code(CURR_PHASE_W));
    }
    else
    {
        USART_LOG("I0 calib FAILED: use nominal 2048, check motor is stopped\r\n");
    }
    BOOT_MARK(6);   /* 到这里说明 ADC 标定的 256 次采样全部完成，ADC 没死等 */

    /* ---- 3.55 电流示波通道：注册 RTT 通道 1（J-Scope 用，10kHz 全采样） ----
     *  RTT -> VOFA */
    foc_scope_init();
    BOOT_MARK(8);

    /* ---- 4. 按键：全局初始化（GPIO + 扫描线程），只调一次 ---- */
    app_key_begin();
    BOOT_MARK(7);

    /* ---- 4.5 磁编码器 AS5600（软件 I2C：PA0=SCL，PA1=SDA） ---- */
    as5600_init();


    rt_thread_t tid;
    tid = rt_thread_create("Key", thread_key_entry, RT_NULL,
                           1024, 10, 10);
    if (tid != RT_NULL)
    {
        rt_thread_startup(tid);
    }

    /* 编码器线程：优先级比按键高，保证 1ms 节拍不被按键打印拖慢 */
    tid = rt_thread_create("Enc", thread_enc_entry, RT_NULL,
                           1024, 8, 10);
    if (tid != RT_NULL)
    {
        rt_thread_startup(tid);
    }


    BOOT_MARK(10);


    /* ---- 6. main 主循环 ----
     * 角度/速度由 "Enc" 线程以 1ms 周期更新（见 thread_enc_entry），
     * 这里只负责 500ms 打一次状态，避免刷屏。
     * SEGGER_RTT_printf 不支持 %f，所以角度/转速都放大 10 倍按整数打。 */
    {
        uint8_t print_div = 0U;
        uint32_t irq_last = 0U;    /* 上次打印时的中断计数，用来算 10kHz 中断是否跟得上 */
        float spd_sum = 0.0f;      /* 500ms 内速度累加，用于算平均（瞬时值会被混叠骗） */
        float spd_min = 1.0e9f;
        float spd_max = -1.0e9f;
        uint8_t spd_n = 0U;

        while (1)
        {
            /* 每 10ms 采一次速度做统计：瞬时的 spd 看不出是"偏慢"还是"在抖" */
            {
                float spd_now = as5600_get_speed_rpm();

                spd_sum += spd_now;
                if (spd_now < spd_min) { spd_min = spd_now; }
                if (spd_now > spd_max) { spd_max = spd_now; }
                spd_n++;
            }

            if (++print_div >= 50U)        /* 50 × 10ms = 500ms */
            {
                uint32_t irq_now = s_foc_irq_cnt;
                int16_t  iu = curr_adc_get_amp(CURR_PHASE_U);
                int16_t  iv = curr_adc_get_amp(CURR_PHASE_V);
                float    th = as5600_get_theta_e();
                float    c  = cosf(th);
                float    s_ = sinf(th);
                /* Clarke + Park：把三相电流投到 dq，id 应接近 0，iq 才出力。
                 * 标定准不准、有没有力矩，看这两个数最直接。 */
                float    i_alpha = (float)iu * 0.001f;
                float    i_beta  = ((float)iu + 2.0f * (float)iv) * 0.0005773503f;  /* /sqrt(3) */
                float    id_ma   = ( i_alpha * c + i_beta * s_) * 1000.0f;
                float    iq_ma   = (-i_alpha * s_ + i_beta * c) * 1000.0f;
                float    spd_avg = (spd_n > 0U) ? (spd_sum / (float)spd_n) : 0.0f;

                print_div = 0U;

                /* dIrq 正常 5000；spd avg/min/max 看是稳态偏差还是振荡；
                 * id 接近 0 说明零偏标定正确，id 很大说明角度还是偏的 */
                SEGGER_RTT_printf(0,
                    "irq=+%u run=%d I=%d,%d,%d | spd avg=%d min=%d max=%d | the=%d id=%d iq=%d\r\n",
                    (unsigned)(irq_now - irq_last),
                    (int)s_motor_run,
                    (int)iu, (int)iv, (int)curr_adc_get_amp(CURR_PHASE_W),
                    (int)(spd_avg * 10.0f),
                    (int)(spd_min * 10.0f),
                    (int)(spd_max * 10.0f),
                    (int)(th * 572.9578f),
                    (int)id_ma,
                    (int)iq_ma);

                irq_last = irq_now;
                spd_sum  = 0.0f;
                spd_min  = 1.0e9f;
                spd_max  = -1.0e9f;
                spd_n    = 0U;
            }

            rt_thread_mdelay(10);
        }
    }
}
