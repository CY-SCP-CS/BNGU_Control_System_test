#ifndef APP_SENTRY_YAW_WINDOW_H
#define APP_SENTRY_YAW_WINDOW_H
#include "app_sentry_yaw_raw.h"
/* All integrals share [start,end]. Inputs use previous-sample ZOH; measured
 * velocities use trapezoids. Encoder endpoints are independent cross-checks.
 * These are sampled-signal integrals, not proof of true shaft torque. */
typedef struct {
    uint32_t last_us, span_us;
    float q0[2], v0[2], previous_v[2], previous_u[4];
    float iv[2], iu[4], isign[2], igyro;
    uint16_t samples;
    uint8_t initialized, flags, age, phase_step, ready;
} yaw_window_t;
static inline void yaw_window_i32(uint8_t *p, float value, uint8_t *flags)
{
    int32_t x=0;
    if (!isfinite(value) || value < -2147483000.f || value > 2147483000.f) *flags|=64U;
    else x=(int32_t)lroundf(value);
    for (unsigned j=0;j<4;++j) p[j]=(uint8_t)((uint32_t)x>>(8*j));
}
static inline void yaw_window_begin(yaw_window_t *s, uint32_t now,
    uint8_t phase_step, uint8_t flags, uint8_t age,
    const float q[2], const float v[2], const float u[4])
{
    memset(s,0,sizeof(*s));s->initialized=1;s->last_us=now;
    s->phase_step=phase_step;s->flags=flags;s->age=age;
    memcpy(s->q0,q,sizeof(s->q0));memcpy(s->v0,v,sizeof(s->v0));
    memcpy(s->previous_v,v,sizeof(s->previous_v));memcpy(s->previous_u,u,sizeof(s->previous_u));
}
static inline void yaw_window_update(yaw_window_t *s, uint32_t now,
    uint8_t phase_step, uint8_t flags, uint8_t age,
    const float q[2], const float v[2], const float u[4])
{
    if (!s->initialized || s->ready) {yaw_window_begin(s,now,phase_step,flags,age,q,v,u);return;}
    uint32_t dt_us=now-s->last_us;s->last_us=now;
    if (!dt_us || dt_us>2000U) flags|=YAW_ID_TIMING;
    if (phase_step!=s->phase_step) flags|=64U;
    s->flags=(uint8_t)(((s->flags|flags)&~1U)|(s->flags&flags&1U));
    if (age>s->age) s->age=age;
    float dt=dt_us*1e-6f;
    for (unsigned j=0;j<2;++j) {
        if (!isfinite(q[j]) || !isfinite(v[j])) s->flags|=64U;
        s->iv[j]+=.5f*(s->previous_v[j]+v[j])*dt;
        s->isign[j]+=.5f*(tanhf(s->previous_v[j]/.05f)+tanhf(v[j]/.05f))*dt;
    }
    s->igyro+=.5f*(s->previous_v[0]+s->previous_v[1]+v[0]+v[1])*dt;
    for (unsigned j=0;j<4;++j) {
        if (!isfinite(u[j])) s->flags|=64U;
        s->iu[j]+=s->previous_u[j]*dt;
    }
    memcpy(s->previous_v,v,sizeof(s->previous_v));memcpy(s->previous_u,u,sizeof(s->previous_u));
    s->span_us+=dt_us;
    if (++s->samples>=SENTRY_YAW_ID_WINDOW_MS) s->ready=1;
}
/* Called on the same endpoint as the v6 snapshot. Keep one continuous sequence
 * for v6/v7; retaining the v6 prefix preserves the 100 Hz frequency data. */
static inline void yaw_window_pack(yaw_window_t *s, uint8_t *packet,
    const float q[2], const float v[2], const float u[4], uint8_t flags, uint8_t age)
{
    uint32_t now=s->last_us;uint8_t phase_step=packet[3];
    packet[2]=7U;
    if (s->span_us>65535U) s->flags|=64U;
    yaw_raw_u16(packet+46,(uint16_t)s->span_us);
    for (unsigned j=0;j<2;++j) {
        yaw_raw_u16(packet+48+2*j,(uint16_t)yaw_raw_quantize(s->q0[j]*8192.f/6.283185307179586f,&s->flags));
        yaw_raw_u16(packet+52+2*j,(uint16_t)yaw_raw_quantize(s->v0[j]*1000.f,&s->flags));
        yaw_window_i32(packet+56+4*j,s->iv[j]*1e9f,&s->flags);
        yaw_window_i32(packet+64+4*j,s->iu[j]*1e6f,&s->flags);
        yaw_window_i32(packet+72+4*j,s->iu[j+2]*1e6f,&s->flags);
        yaw_window_i32(packet+80+4*j,s->isign[j]*1e6f,&s->flags);
    }
    yaw_window_i32(packet+88,s->igyro*1e9f,&s->flags);
    packet[92]=s->flags;packet[93]=s->age;
    yaw_raw_u16(packet+94,yaw_raw_crc(packet,94));
    /* New window starts at this endpoint; no lost millisecond between windows. */
    yaw_window_begin(s,now,phase_step,flags,age,q,v,u);
}
#endif
