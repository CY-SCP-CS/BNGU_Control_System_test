#ifndef SENTRY_YAW_SHADOW_H
#define SENTRY_YAW_SHADOW_H
#include <math.h>

/* Pure geometry for 10 ms preview and 1 ms feedback. Signed wheel speeds in mm/s.
 * Inputs are the unmodified planar target, nominal drive signs and measured
 * steering errors. The output has no reference to any motor or control state. */
typedef struct {
    float omega, drive[2], angle_delta[2];
} yaw_shadow_t;

static inline yaw_shadow_t yaw_candidate(float prev, float vx, float vy, float gyro,
    float left, float right, float err_l, float err_r, int blocked,
    float half_track, float half_base, int live)
{
    yaw_shadow_t out = {0};
    out.drive[0] = left;
    out.drive[1] = right;
    if (blocked || !isfinite(gyro) || fabsf(gyro) > 15.0f ||
        !isfinite(vx) || !isfinite(vy) || !isfinite(prev) ||
        !isfinite(err_l) || !isfinite(err_r) ||
        fabsf(err_l) > 1.39626f || fabsf(err_r) > 1.39626f) return out;
    float speed = sqrtf(vx*vx + vy*vy);
    if (speed <= 120.0f || !isfinite(speed) || left == 0 || right == 0) return out;
    /* Smooth low-speed taper. Bound tangential correction to 5% in preview (3% live),
     * so the nominal wheel direction changes by less than 2.87 degrees. */
    float arm = sqrtf(half_track*half_track + half_base*half_base);
    float cap = live ? fminf(0.10f, 0.03f * speed / arm) : fminf(0.25f, 0.05f * speed / arm);
    float weight = fminf(1.0f, (speed-120.0f)/280.0f);
    float demand = -copysignf(fminf(cap, (live ? 0.15f : 0.35f)*fmaxf(0.0f,fabsf(gyro)-0.02f))*weight, gyro);
    /* Limit growth to 2 rad/s^2. Drop immediately on stop or wrong polarity. */
    if (prev*demand <= 0.0f) prev = 0.0f;
    out.omega = copysignf(fminf(fabsf(demand),fabsf(prev)+(live ? 0.002f : 0.02f)),demand);
    if (out.omega == 0.0f) return out;
    for (int i=0; i<2; ++i) {
        float w = i ? -out.omega : out.omega;
        float x = vx - w*half_track, y = vy + w*half_base;
        out.drive[i] = copysignf(sqrtf(x*x+y*y),out.drive[i]);
        out.angle_delta[i] = atan2f(vx*y-vy*x, vx*x+vy*y);
    }
    return out;
}
static inline yaw_shadow_t yaw_preview(float prev, float vx, float vy, float gyro,
    float left, float right, float err_l, float err_r, int blocked,
    float half_track, float half_base)
{
    return yaw_candidate(prev,vx,vy,gyro,left,right,err_l,err_r,blocked,half_track,half_base,0);
}
#endif
