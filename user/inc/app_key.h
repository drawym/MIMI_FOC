/**
  ******************************************************************************
  * @file    app_key.h
  * @brief   按键检测与事件广播（纯 C，不依赖 RTOS）
  ******************************************************************************
  */

#ifndef APP_KEY_H
#define APP_KEY_H

#include <stdint.h>
#include "flexible_button.h"

/* 按键编号 */
typedef enum
{
    APP_KEY_1 = 0,   /* PB4：启动 */
    APP_KEY_2,       /* PB5：暂停 */
    APP_KEY_NUM
} app_key_id_t;

/* 单个按键事件 */
typedef struct
{
    uint8_t id;
    uint8_t event;
} app_key_msg_t;

/* 每个订阅者的事件队列深度（必须是 2 的幂） */
#define APP_KEY_QUEUE_SIZE   32u
#define APP_KEY_QUEUE_MASK   (APP_KEY_QUEUE_SIZE - 1u)

/* 事件到达通知钩子 */
typedef void (*app_key_notify_fn)(void *user);

/* 订阅者句柄 */
typedef struct
{
    app_key_msg_t     q[APP_KEY_QUEUE_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    app_key_notify_fn notify;
    void             *notify_user;
} app_key_sub_t;

void           app_key_init(void);
void           app_key_scan(void);
app_key_sub_t *app_key_subscribe(app_key_sub_t *sub,
                                 app_key_notify_fn notify, void *user);
uint8_t        app_key_get(app_key_sub_t *sub, app_key_id_t *id,
                           flex_button_event_t *event);

#endif /* APP_KEY_H */
