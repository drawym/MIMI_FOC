/**
  ******************************************************************************
  * @file    app_key_rtos.c
  * @brief   按键模块 RT-Thread 适配：扫描线程 + 监听器 + 事件泵
  ******************************************************************************
  */

#include <rtthread.h>
#include "app_key_rtos.h"

#define KEY_SCAN_THREAD_PRIO   20
#define KEY_SCAN_THREAD_TICK   10
#define KEY_SCAN_STACK_SIZE    512
#define KEY_SCAN_PERIOD_MS     (1000U / FLEX_BTN_SCAN_FREQ_HZ)   /* 20ms */

static rt_thread_t s_scan_thread = RT_NULL;
static uint8_t     s_started = 0u;

/* 扫描线程：固定周期扫描按键 */
static void key_scan_entry(void *parameter)
{
    (void)parameter;

    while (1)
    {
        app_key_scan();
        rt_thread_mdelay(KEY_SCAN_PERIOD_MS);
    }
}

/* 全局初始化：GPIO + 扫描线程 */
void app_key_begin(void)
{
    if (s_started != 0u)
    {
        return;
    }

    app_key_init();

    s_scan_thread = rt_thread_create("key_scan",
                                     key_scan_entry,
                                     RT_NULL,
                                     KEY_SCAN_STACK_SIZE,
                                     KEY_SCAN_THREAD_PRIO,
                                     KEY_SCAN_THREAD_TICK);
    if (s_scan_thread != RT_NULL)
    {
        rt_thread_startup(s_scan_thread);
        s_started = 1u;
    }
}

/* 事件到达：释放监听器信号量 */
static void watcher_notify(void *user)
{
    app_key_watcher_t *w = (app_key_watcher_t *)user;

    rt_sem_release(&w->sem);
}

/* 初始化一个监听器 */
void app_key_watcher_init(app_key_watcher_t *w)
{
    if (w == RT_NULL)
    {
        return;
    }

    rt_memset(w, 0, sizeof(*w));
    rt_sem_init(&w->sem, "key_w", 0, RT_IPC_FLAG_FIFO);
    app_key_subscribe(&w->sub, watcher_notify, w);
}

/* 注册"键+事件 -> 回调" */
void app_key_on(app_key_watcher_t *w,
                app_key_id_t key,
                flex_button_event_t event,
                app_key_cb_t cb)
{
    uint8_t i;

    if ((w == RT_NULL) || (cb == RT_NULL))
    {
        return;
    }

    for (i = 0; i < APP_KEY_BIND_MAX; i++)
    {
        if (w->binds[i].cb == RT_NULL)
        {
            w->binds[i].key   = (uint8_t)key;
            w->binds[i].event = (uint8_t)event;
            w->binds[i].cb    = cb;
            return;
        }
    }
}

/* 分发事件到匹配的回调 */
static void key_dispatch(app_key_watcher_t *w,
                         app_key_id_t key,
                         flex_button_event_t event)
{
    uint8_t i;
    uint8_t k = (uint8_t)key;
    uint8_t e = (uint8_t)event;

    for (i = 0; i < APP_KEY_BIND_MAX; i++)
    {
        app_key_cb_t cb = w->binds[i].cb;
        if (cb == RT_NULL)
        {
            continue;
        }
        if (((w->binds[i].key == k) || (w->binds[i].key == (uint8_t)APP_KEY_ANY_ID)) &&
            ((w->binds[i].event == e) || (w->binds[i].event == (uint8_t)APP_KEY_ANY_EVENT)))
        {
            cb(key, event);
        }
    }
}

/* 事件泵：取一个事件并执行回调 */
void app_key_pump(app_key_watcher_t *w, rt_int32_t timeout)
{
    app_key_id_t        key;
    flex_button_event_t event;

    if (w == RT_NULL)
    {
        return;
    }

    if (rt_sem_take(&w->sem, timeout) == RT_EOK)
    {
        if (app_key_get(&w->sub, &key, &event))
        {
            key_dispatch(w, key, event);
        }
    }
}
