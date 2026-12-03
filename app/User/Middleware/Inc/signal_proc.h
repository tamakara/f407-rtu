#ifndef SIGNAL_PROC_H
#define SIGNAL_PROC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float alpha;
  float y;
  bool initialized;
} iir_lpf_t;

typedef struct
{
  float k;
  float b;
} linear_calib_t;

bool iir_lpf_init(iir_lpf_t *f, float alpha);
bool iir_lpf_set_alpha(iir_lpf_t *f, float alpha);
void iir_lpf_reset(iir_lpf_t *f);
float iir_lpf_update(iir_lpf_t *f, float x);

void linear_calib_init(linear_calib_t *c, float k, float b);
bool linear_calib_fit(linear_calib_t *c, float x1, float y1, float x2, float y2);
float linear_calib_apply(const linear_calib_t *c, float x);

#endif /* SIGNAL_PROC_H */
