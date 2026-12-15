#ifndef APP_SENTRY_YAW_REFERENCE_H
#define APP_SENTRY_YAW_REFERENCE_H
#include <math.h>
#include <stdint.h>
typedef struct {float angle,rate;uint8_t initialized;} yaw_reference_t;
/* Exact ZOH solution of r''+2*w*r'+w*w*r=w*w*target.
 * Critical damping belongs to this reference generator, not proof of the plant.
 * Wrapped target uses the shortest local rotation. */
static inline uint8_t yaw_reference_update(yaw_reference_t *s,float target,float measured,float dt,float w)
{
    if(!isfinite(target)||!isfinite(measured)||!isfinite(dt)||!isfinite(w)||dt<=0||w<=0)return 0;
    if(!s->initialized) {s->angle=measured;s->rate=0;s->initialized=1;}
    float error=remainderf(s->angle-target,6.28318530718f);
    float c=s->rate+w*error;float decay=expf(-w*dt);
    s->angle=remainderf(target+(error+c*dt)*decay,6.28318530718f);
    s->rate=(s->rate-w*c*dt)*decay;
    return isfinite(s->angle)&&isfinite(s->rate);
}
#endif
