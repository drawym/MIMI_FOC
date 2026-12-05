/**
  ******************************************************************************
  * @file    as5600.c
  * @brief   AS5600 磁编码器驱动实现
  *
  *  角度回绕的处理是这里唯一需要动脑的地方：
  *      编码器输出的是单圈绝对角度 0~4095，转过 4095 后回到 0。
  *      直接做差会得到 -4095 这种巨大跳变，所以要把差值折算到 ±2048 内：
  *        delta > +2048 -> 实际是反转（减去 4096）
  *        delta < -2048 -> 实际是正转（加上 4096）
  *      前提是两次采样间转过不到半圈，否则方向无法判断。
  ******************************************************************************
  */

#include "as5600.h"
#include "iic.h"
#include <rtthread.h>

/* ---- 内部状态 ---- */
static uint16_t s_angle_raw   = 0U;      /* 最近一次读到的角度码值 */
static uint16_t s_last_angle  = 0U;      /* 上一次用于差分计算的角度 */
static rt_tick_t s_last_tick  = 0U;      /* 上一次更新的系统 tick */
static float    s_speed_rpm   = 0.0f;    /* 当前机械转速 */
static float    s_total_code  = 0.0f;    /* 累计转过的码值（可正负，用于算圈数） */
static uint8_t  s_started     = 0U;      /* 0=还没建立基准，第一次 update 只做初始化 */
static uint8_t  s_speed_div   = 0U;      /* 速度分频计数：每 10 次（10ms）算一次 */
static float    s_elec_offset = AS5600_ELEC_OFFSET;  /* 电角度零偏（可运行时标定） */
static float    s_elec_dir    = AS5600_ELEC_DIR;     /* 电角度方向（+1/-1，可标定） */

/**
  * @brief  把 0~4095 的单圈角度差折算成 ±2048 以内的真实增量
  * @param  now  本次角度
  * @param  last 上次角度
  * @retval 真实增量，正=逆时针，负=顺时针
  */
static int32_t as5600_unwrap(uint16_t now, uint16_t last)
{
  int32_t delta;

  delta = (int32_t)now - (int32_t)last;

  if (delta > 2048)
  {
    delta -= 4096;      /* 越过 4095→0 边界且方向为负 */
  }
  else if (delta < -2048)
  {
    delta += 4096;      /* 越过 0→4095 边界且方向为正 */
  }

  return delta;
}

/**
  * @brief  读原始角度寄存器（0~4095，单圈绝对）
  * @retval 角度码值；读失败沿用上一次的值
  */
static uint16_t as5600_read_raw_angle(void)
{
  uint8_t buf[2];

  if (iic_read_regs8(AS5600_I2C_ADDR, AS5600_REG_RAW_ANGLE, buf, 2U) != 0U)
  {
    return s_angle_raw;         /* 读失败沿用上次值，避免速度算出一个巨大跳变 */
  }

  /* 高字节低 4 位是角度 [11:8]，低字节是 [7:0] */
  s_angle_raw = (uint16_t)(((uint16_t)(buf[0] & 0x0FU) << 8) | (uint16_t)buf[1]);

  return s_angle_raw;
}

void as5600_init(void)
{
  iic_init();
  rt_thread_mdelay(2);          /* 等芯片上电稳定，手册要求 >1.5ms */

  s_angle_raw  = 0U;
  s_started    = 0U;
  s_speed_rpm  = 0.0f;
  s_total_code = 0.0f;
}

void as5600_update(void)
{
  uint16_t raw;
  rt_tick_t now_tick;
  int32_t delta;
  int32_t dt_ms;

  raw      = as5600_read_raw_angle();
  now_tick = rt_tick_get();

  if (s_started == 0U)
  {
    /* 第一次只建立基准，不算速度 */
    s_last_angle = raw;
    s_last_tick  = now_tick;
    s_started    = 1U;
    s_speed_rpm  = 0.0f;
    return;
  }

  /* 速度每 10 次调用算一遍（10 × 1ms = 10ms）：
   * 为什么不在 1ms 上直接差分？12 位量化下，1 码 = 1.53e-3 rad，
   * 除以 1ms 就是 1.5 rad/s ≈ 14rpm 的量化噪声，速度环会被噪声带得抖。
   * 10ms 差分把噪声压到 1.4rpm 量级，这也是仿真的实际工况。 */
  s_speed_div++;
  if (s_speed_div < AS5600_SPEED_DECIM)
  {
    return;
  }
  s_speed_div = 0U;

  delta = as5600_unwrap(raw, s_last_angle);

  /* 用真实经过的 tick 算间隔，调用周期有小抖动也不会影响速度精度 */
  dt_ms = (int32_t)(((now_tick - s_last_tick) * 1000U) / RT_TICK_PER_SECOND);
  if (dt_ms <= 0)
  {
    dt_ms = 1;                  /* 防止同一 tick 内被调两次时除零 */
  }

  /* rpm = 转过码值/4096 圈 x 60 秒 ÷ 间隔秒数
   *     = delta/4096 x 60000/dt_ms */
  /* 速度方向要和电角度方向保持一致：方向标定为 -1 时，物理正转对应 θe 减小，
   * 若速度不跟着取反，速度环会把"正转"当成"反转"，越纠越偏。 */
  s_speed_rpm = s_elec_dir * ((float)delta * 60000.0f)
                           / (AS5600_RESOLUTION * (float)dt_ms);

  s_total_code += (float)delta;
  s_last_angle  = raw;
  s_last_tick   = now_tick;
}

uint16_t as5600_get_angle_raw(void)
{
  return s_angle_raw;
}

float as5600_get_angle_deg(void)
{
  return ((float)s_angle_raw * 360.0f) / AS5600_RESOLUTION;
}

float as5600_get_speed_rpm(void)
{
  return s_speed_rpm;
}

int32_t as5600_get_turn_count(void)
{
  return (int32_t)(s_total_code / AS5600_RESOLUTION);
}

float as5600_get_theta_e(void)
{
  const float two_pi = 6.2831853f;
  float theta;

  /* 机械角(rad) = 码值/4096 x 2pi
   * 电角度     = 机械角 x 极对数 x 方向 + 零偏
   * 方向/零偏在 as5600.h 里配，或用运行时标定接口写入 */
  theta = ((float)s_angle_raw * two_pi / AS5600_RESOLUTION)
        * (float)AS5600_POLE_PAIRS * s_elec_dir + s_elec_offset;

  /* 折回 0~2pi，模型要求的就是这个范围 */
  while (theta >= two_pi)
  {
    theta -= two_pi;
  }
  while (theta < 0.0f)
  {
    theta += two_pi;
  }

  return theta;
}

float as5600_get_theta_e_raw(void)
{
  const float two_pi = 6.2831853f;
  float theta;

  /* 不带零偏、方向取 +1 的原生电角度：只给"零偏标定"算法用，
   * 标定程序会同时试 +1/-1 两种方向，看哪个相关性高。 */
  theta = ((float)s_angle_raw * two_pi / AS5600_RESOLUTION)
        * (float)AS5600_POLE_PAIRS;

  while (theta >= two_pi)
  {
    theta -= two_pi;
  }

  return theta;
}

void as5600_set_elec_offset(float offset_rad)
{
  s_elec_offset = offset_rad;
}

float as5600_get_elec_offset(void)
{
  return s_elec_offset;
}

void as5600_set_elec_dir(float dir)
{
  s_elec_dir = (dir < 0.0f) ? -1.0f : 1.0f;
}

float as5600_get_elec_dir(void)
{
  return s_elec_dir;
}
