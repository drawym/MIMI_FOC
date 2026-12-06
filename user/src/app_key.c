/**
  ******************************************************************************
  * @file    app_key.c
  * @brief   按键检测与事件广播（基于 FlexibleButton，不依赖 RTOS）
  *
  *  KEY1=PB4（启动）  KEY2=PB5（暂停），上拉输入，按下接地。
  ******************************************************************************
  */

#include "app_key.h"
#include "at32f435_437.h"

#define APP_KEY_SHORT_MS        1000    /* 短按上限 */
#define APP_KEY_LONG_MS         2000    /* 长按起点 */
#define APP_KEY_HOLD_MS         3000    /* 长按保持 */
#define APP_KEY_PRESSED_LEVEL   0       /* 按下为低电平 */
#define APP_KEY_MAX_SUBS        2       /* 最多订阅者数 */

typedef struct
{
    gpio_type *port;
    uint16_t   pin;
} app_key_gpio_t;

static const app_key_gpio_t s_gpio[APP_KEY_NUM] =
{
    [APP_KEY_1] = { GPIOB, GPIO_PINS_4 },
    [APP_KEY_2] = { GPIOB, GPIO_PINS_5 },
};

static flex_button_t  s_btn[APP_KEY_NUM];
static app_key_sub_t *s_subs[APP_KEY_MAX_SUBS];

/* 配置按键引脚为上拉输入 */
static void app_key_gpio_init(void)
{
    gpio_init_type g;

    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    gpio_default_para_init(&g);
    g.gpio_pins = GPIO_PINS_4 | GPIO_PINS_5;
    g.gpio_mode = GPIO_MODE_INPUT;
    g.gpio_pull = GPIO_PULL_UP;
    gpio_init(GPIOB, &g);
}

/* 读按键原始电平（FlexibleButton 回调） */
static uint8_t app_key_read(void *arg)
{
    flex_button_t *btn = (flex_button_t *)arg;
    app_key_id_t   id  = (app_key_id_t)btn->id;

    return (uint8_t)(gpio_input_data_bit_read(s_gpio[id].port,
                                              s_gpio[id].pin) != RESET);
}

/* 向订阅者队列投递一个事件 */
static void app_key_ring_put(app_key_sub_t *s, uint8_t id, uint8_t event)
{
    uint16_t next = (uint16_t)((s->head + 1u) & APP_KEY_QUEUE_MASK);

    if (next == s->tail)
    {
        return;   /* 队列满，丢弃 */
    }

    s->q[s->head].id    = id;
    s->q[s->head].event = event;
    s->head             = next;

    if (s->notify != 0)
    {
        s->notify(s->notify_user);
    }
}

/* 广播事件给所有订阅者 */
static void app_key_publish(app_key_id_t id, flex_button_event_t event)
{
    uint8_t i;

    for (i = 0; i < APP_KEY_MAX_SUBS; i++)
    {
        if (s_subs[i] != 0)
        {
            app_key_ring_put(s_subs[i], (uint8_t)id, (uint8_t)event);
        }
    }
}

/* 按键事件回调（FlexibleButton 回调） */
static void app_key_on_event(void *arg)
{
    flex_button_t *btn = (flex_button_t *)arg;

    app_key_publish((app_key_id_t)btn->id, (flex_button_event_t)btn->event);
}

/* 扫描一次按键 */
void app_key_scan(void)
{
    flex_button_scan();
}

/* 初始化按键：GPIO + 注册 */
void app_key_init(void)
{
    int i;

    for (i = 0; i < APP_KEY_MAX_SUBS; i++)
    {
        s_subs[i] = 0;
    }

    app_key_gpio_init();

    for (i = 0; i < APP_KEY_NUM; i++)
    {
        s_btn[i].id                     = (uint8_t)i;
        s_btn[i].usr_button_read        = app_key_read;
        s_btn[i].cb                     = app_key_on_event;
        s_btn[i].pressed_logic_level    = APP_KEY_PRESSED_LEVEL;
        s_btn[i].short_press_start_tick = FLEX_MS_TO_SCAN_CNT(APP_KEY_SHORT_MS);
        s_btn[i].long_press_start_tick  = FLEX_MS_TO_SCAN_CNT(APP_KEY_LONG_MS);
        s_btn[i].long_hold_start_tick   = FLEX_MS_TO_SCAN_CNT(APP_KEY_HOLD_MS);
        flex_button_register(&s_btn[i]);
    }
}

/* 订阅按键事件 */
app_key_sub_t *app_key_subscribe(app_key_sub_t *sub,
                                 app_key_notify_fn notify, void *user)
{
    int i;
    int free_slot = -1;

    if (sub == 0)
    {
        return 0;
    }

    for (i = 0; i < APP_KEY_MAX_SUBS; i++)
    {
        if (s_subs[i] == sub)
        {
            sub->notify      = notify;
            sub->notify_user = user;
            return sub;
        }
    }

    sub->head        = 0;
    sub->tail        = 0;
    sub->notify      = notify;
    sub->notify_user = user;

    for (i = 0; i < APP_KEY_MAX_SUBS; i++)
    {
        if (s_subs[i] == 0)
        {
            free_slot = i;
            break;
        }
    }

    if (free_slot < 0)
    {
        return 0;
    }

    s_subs[free_slot] = sub;
    return sub;
}

/* 非阻塞取一个事件，返回 1=取到 */
uint8_t app_key_get(app_key_sub_t *sub, app_key_id_t *id,
                    flex_button_event_t *event)
{
    if (sub == 0)
    {
        return 0;
    }
    if (sub->tail == sub->head)
    {
        return 0;
    }

    if (id != 0)
    {
        *id = (app_key_id_t)sub->q[sub->tail].id;
    }
    if (event != 0)
    {
        *event = (flex_button_event_t)sub->q[sub->tail].event;
    }

    sub->tail = (uint16_t)((sub->tail + 1u) & APP_KEY_QUEUE_MASK);
    return 1;
}
