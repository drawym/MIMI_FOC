#include <rtthread.h>
#include "tmr1_pwm.h"
#include "curr_adc.h"
#include "angle_adc.h"
#include "app_key_rtos.h"
#include "foc_speed.h"

/* 50% 占空比：三相等电位的零矢量 */
#define CCR_50   ((uint16_t)((TMR1_PWM_ARR + 1U) / 2U))

static volatile uint8_t s_motor_run = 0U;   /* 1=运行，0=停止 */

/* 三相输出零矢量 */
static void motor_stop_output(void)
{
    tmr1_pwm_set_ccr(TMR1_CH_U, CCR_50);
    tmr1_pwm_set_ccr(TMR1_CH_V, CCR_50);
    tmr1_pwm_set_ccr(TMR1_CH_W, CCR_50);
}

/* 10kHz 控制中断：先更新角度，再按相电流跑一次 FOC */
static void foc_step(void)
{
    angle_adc_step();                       /* 读 PA0、推进标定、更新角度与转速 */

    if (s_motor_run == 0U)
    {
        return;
    }

    foc_speed_step(curr_adc_get_amp(CURR_PHASE_U),
                   curr_adc_get_amp(CURR_PHASE_V),
                   curr_adc_get_amp(CURR_PHASE_W));
}

/* KEY1：启动（模型内部 Align -> I/f -> 闭环） */
static void on_key1_click(app_key_id_t key, flex_button_event_t event)
{
    (void)key;
    (void)event;

    s_motor_run = 0U;                       /* 先停一拍，避免与中断并发改模型状态 */
    foc_speed_start(FOC_SPEED_CLOSED_RPM);
    s_motor_run = 1U;
}

/* KEY2：停机 */
static void on_key2_click(app_key_id_t key, flex_button_event_t event)
{
    (void)key;
    (void)event;

    s_motor_run = 0U;
    foc_speed_init();
    motor_stop_output();
}

static app_key_watcher_t s_key_watcher;

/* 按键线程：注册回调并轮询事件 */
static void thread_key_entry(void *parameter)
{
    (void)parameter;

    app_key_watcher_init(&s_key_watcher);
    app_key_on(&s_key_watcher, APP_KEY_1, FLEX_BTN_PRESS_CLICK, on_key1_click);
    app_key_on(&s_key_watcher, APP_KEY_2, FLEX_BTN_PRESS_CLICK, on_key2_click);

    while (1)
    {
        app_key_pump(&s_key_watcher, RT_WAITING_NO);
        rt_thread_mdelay(10);
    }
}

int main(void)
{
    rt_thread_t tid;

    rt_kprintf("[INIT] main enter\n");

    tmr1_pwm_init();            /* 10kHz 三相互补 PWM，初始 50% 零矢量 */
    rt_kprintf("[INIT] pwm ok\n");

    curr_adc_init();            /* ADC1 注入组：U/V/W 三相电流 */
    rt_kprintf("[INIT] curr adc ok\n");

    rt_kprintf("[INIT] curr cal=%d\n", (int)curr_adc_calibrate());

    angle_adc_init();           /* ADC2 连续转换：PA0 角度模拟量 */
    rt_kprintf("[INIT] angle adc ok\n");

    curr_adc_set_done_callback(foc_step);

    angle_adc_calibrate();      /* 强拖 1.2 圈，量出角度输出的真实电压量程 */
    rt_kprintf("[INIT] angle cal done\n");

    foc_speed_init();           /* 模型状态机与积分器清零 */

    app_key_begin();

    tid = rt_thread_create("Key", thread_key_entry, RT_NULL, 1024, 10, 10);
    if (tid != RT_NULL)
    {
        rt_thread_startup(tid);
    }

    rt_kprintf("[INIT] all done, KEY1=start\n");

    while (1)
    {
        rt_thread_mdelay(100);
    }
}
