/**
  ******************************************************************************
  * @file    as5600.c
  * @brief   AS5600 磁编码器驱动：读机械角度、按 10ms 滑窗算转速
  *
  * 线程 1ms 调一次 as5600_update()：读角度，每 10 次算一次转速。
  * FOC 直接取最近一次的原始角度和转速（零阶保持，不做插补）。
  ******************************************************************************
  */

#include "as5600.h"
#include "iic.h"
#include <rtthread.h>

#define TWO_PI   6.2831853f

static uint16_t s_angle_raw     = 0U;    /* 最近一次角度码值 0~4095 */
static uint16_t s_spd_prev_raw  = 0U;    /* 上次测速起点的角度码值 */
static uint32_t s_spd_prev_tick = 0U;    /* 上次测速起点的系统 tick */
static uint8_t  s_spd_div       = 0U;    /* 测速分频计数 */
static float    s_speed_rpm     = 0.0f;  /* 滑窗测得的机械转速 rpm */
static float    s_elec_offset   = AS5600_ELEC_OFFSET;   /* 电角度零偏 rad */
static float    s_elec_dir      = AS5600_ELEC_DIR;      /* 电角度方向 +1/-1 */

/* 把 0~4095 的角度差折算到 ±2048 以内 */
static int32_t as5600_unwrap(uint16_t now, uint16_t last)
{
  int32_t delta = (int32_t)now - (int32_t)last;

  if (delta > 2048)
  {
    delta -= 4096;
  }
  else if (delta < -2048)
  {
    delta += 4096;
  }

  return delta;
}

/* 读原始角度（0~4095），成功返回 1；失败沿上次值返回 0 */
static uint8_t as5600_read_raw_angle(uint16_t *raw)
{
  uint8_t buf[2];

  if (iic_read_regs8(AS5600_I2C_ADDR, AS5600_REG_RAW_ANGLE, buf, 2U) != 0U)
  {
    *raw = s_angle_raw;
    return 0U;
  }

  s_angle_raw = (uint16_t)(((uint16_t)(buf[0] & 0x0FU) << 8) | (uint16_t)buf[1]);
  *raw        = s_angle_raw;

  return 1U;
}

/* 初始化编码器 */
void as5600_init(void)
{
  iic_init();
  rt_thread_mdelay(2);

  s_angle_raw = 0U;
  as5600_speed_reset();
}

/* 测速基准清零，停机或重新启动时调用 */
void as5600_speed_reset(void)
{
  s_spd_prev_raw  = s_angle_raw;
  s_spd_prev_tick = rt_tick_get();
  s_spd_div       = 0U;
  s_speed_rpm     = 0.0f;
}

/* 线程 1ms 调一次：读角度，每 10 次用 10ms 窗口算一次转速 */
void as5600_update(void)
{
  uint16_t raw;
  uint32_t now;
  int32_t  delta;
  float    dt_s;

  if (as5600_read_raw_angle(&raw) == 0U)
  {
    return;
  }

  s_spd_div++;
  if (s_spd_div < AS5600_SPEED_DECIM)
  {
    return;
  }
  s_spd_div = 0U;

  now   = rt_tick_get();
  delta = as5600_unwrap(raw, s_spd_prev_raw);
  dt_s  = (float)(now - s_spd_prev_tick) * 0.001f;

  if (dt_s <= 0.0f)
  {
    return;
  }

  s_spd_prev_raw  = raw;
  s_spd_prev_tick = now;

  s_speed_rpm = s_elec_dir * ((float)delta * 60.0f)
              / (AS5600_RESOLUTION * dt_s);
}

/* 取 FOC 用电角度（0~2pi）：机械角 × 极对数，加方向与零偏 */
float as5600_get_theta_e(void)
{
  float theta;

  theta = ((float)s_angle_raw * TWO_PI / AS5600_RESOLUTION)
        * (float)AS5600_POLE_PAIRS * s_elec_dir + s_elec_offset;

  while (theta >= TWO_PI)
  {
    theta -= TWO_PI;
  }
  while (theta < 0.0f)
  {
    theta += TWO_PI;
  }

  return theta;
}

/* 取不带零偏、方向为 +1 的原生电角度（仅供零位标定） */
float as5600_get_theta_e_raw(void)
{
  float theta;

  theta = ((float)s_angle_raw * TWO_PI / AS5600_RESOLUTION)
        * (float)AS5600_POLE_PAIRS;

  while (theta >= TWO_PI)
  {
    theta -= TWO_PI;
  }

  return theta;
}

/* 取最近一次算出的机械转速（rpm） */
float as5600_get_speed_rpm(void)
{
  return s_speed_rpm;
}

/* 写入电角度零偏 */
void as5600_set_elec_offset(float offset_rad)
{
  s_elec_offset = offset_rad;
}

/* 写入电角度方向（+1/-1） */
void as5600_set_elec_dir(float dir)
{
  s_elec_dir = (dir < 0.0f) ? -1.0f : 1.0f;
}
