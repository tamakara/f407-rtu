#include "signal_proc.h"
#include <stddef.h>

#define IIR_ALPHA_MIN 0.001f
#define IIR_ALPHA_MAX 1.0f
#define CALIB_MIN_SPAN 1.0e-3f

bool iir_lpf_init(iir_lpf_t *f, float alpha)
{
  if (f == NULL || alpha < IIR_ALPHA_MIN || alpha > IIR_ALPHA_MAX)
  {
    return false;
  }

  f->alpha = alpha;
  f->y = 0.0f;
  f->initialized = false;
  return true;
}

bool iir_lpf_set_alpha(iir_lpf_t *f, float alpha)
{
  if (f == NULL || alpha < IIR_ALPHA_MIN || alpha > IIR_ALPHA_MAX)
  {
    return false;
  }

  f->alpha = alpha;
  return true;
}

void iir_lpf_reset(iir_lpf_t *f)
{
  if (f == NULL)
  {
    return;
  }

  f->y = 0.0f;
  f->initialized = false;
}

float iir_lpf_update(iir_lpf_t *f, float x)
{
  if (f == NULL)
  {
    return x;
  }

  /* 首样本直接赋值为输入值，消除上电从 0 缓慢爬坡的冷启动延迟 */
  if (!f->initialized)
  {
    f->y = x;
    f->initialized = true;
    return f->y;
  }

  /* 一阶 IIR 递推：y[n] = alpha * x[n] + (1 - alpha) * y[n-1] */
  f->y = f->alpha * x + (1.0f - f->alpha) * f->y;
  return f->y;
}

void linear_calib_init(linear_calib_t *c, float k, float b)
{
  if (c == NULL)
  {
    return;
  }

  c->k = k;
  c->b = b;
}

bool linear_calib_fit(linear_calib_t *c, float x1, float y1, float x2, float y2)
{
  if (c == NULL)
  {
    return false;
  }

  float dx = x2 - x1;
  if (dx > -CALIB_MIN_SPAN && dx < CALIB_MIN_SPAN)
  {
    return false;
  }

  c->k = (y2 - y1) / dx;
  c->b = y1 - c->k * x1;
  return true;
}

float linear_calib_apply(const linear_calib_t *c, float x)
{
  if (c == NULL)
  {
    return x;
  }

  return c->k * x + c->b;
}
