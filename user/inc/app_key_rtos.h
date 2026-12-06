/**
  ******************************************************************************
  * @file    app_key_rtos.h
  * @brief   按键模块 RT-Thread 适配：扫描线程 + 监听器 + 事件泵
  *
  *  用法：
  *    main 里调一次 app_key_begin()；
  *    线程里 app_key_watcher_init(&w) + app_key_on(&w, 键, 事件, 回调)；
  *    while(1) 里反复调 app_key_pump(&w, RT_WAITING_NO)。
  ******************************************************************************
  */

#ifndef APP_KEY_RTOS_H
#define APP_KEY_RTOS_H

#include <rtthread.h>
#include "app_key.h"

/* 每个监听器最多注册多少条"键+事件→回调" */
#define APP_KEY_BIND_MAX   6u

/* 通配符 */
#define APP_KEY_ANY_ID     ((app_key_id_t)0xFF)
#define APP_KEY_ANY_EVENT  ((flex_button_event_t)0xFF)

typedef void (*app_key_cb_t)(app_key_id_t key, flex_button_event_t event);

/* 按键监听器：每个线程一个 */
typedef struct app_key_watcher
{
    app_key_sub_t       sub;
    struct rt_semaphore sem;
    struct
    {
        uint8_t      key;
        uint8_t      event;
        app_key_cb_t cb;
    } binds[APP_KEY_BIND_MAX];
} app_key_watcher_t;

void app_key_begin(void);
void app_key_watcher_init(app_key_watcher_t *w);
void app_key_on(app_key_watcher_t *w,
                app_key_id_t key,
                flex_button_event_t event,
                app_key_cb_t cb);
void app_key_pump(app_key_watcher_t *w, rt_int32_t timeout);

#endif /* APP_KEY_RTOS_H */
