#ifndef APP_SENTRY_YAW_RAW_H
#define APP_SENTRY_YAW_RAW_H
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "project_cfg.h"
#define YAW_RAW_SIZE 28U
#define YAW_RAW_ENCODER_SIZE 32U
#define YAW_WINDOW_SIZE 96U
typedef struct {
    uint32_t last_us, span_us;
    float sum[4], previous[4]; /* time integral of last applied u/excitation */
    uint16_t sequence, max_dt;
    uint8_t initialized, flags, age, phase, samples;
} app_sentry_yaw_raw_t;
static inline uint16_t yaw_raw_crc(const uint8_t *p, unsigned n)
{
    uint16_t crc=0xFFFFU;
    while (n--) {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned i=0;i<8;++i) crc=(uint16_t)((crc<<1)^((crc&0x8000U)?0x1021U:0));
    }
    return crc;
}
static inline void yaw_raw_u16(uint8_t *p, uint16_t x) { p[0]=(uint8_t)x; p[1]=(uint8_t)(x>>8); }
static inline int16_t yaw_raw_quantize(float x, uint8_t *flags)
{
    if (!isfinite(x) || x < -32767 || x > 32767) { *flags |= 64U; return 0; }
    return (int16_t)lroundf(x);
}
/* v4: append two signed native encoder counts (8192/revolution), then CRC.
 * Both coordinates use the mechanical positive direction and calibrated zero. */
static inline void yaw_raw_append_encoders(uint8_t frame[YAW_RAW_ENCODER_SIZE],
    float large_angle, float small_angle)
{
    const float counts_per_rad=8192.0f/6.2831853071795864769f;
    frame[2]=4U;
    yaw_raw_u16(frame+26,(uint16_t)yaw_raw_quantize(large_angle*counts_per_rad,frame+22));
    yaw_raw_u16(frame+28,(uint16_t)yaw_raw_quantize(small_angle*counts_per_rad,frame+22));
    yaw_raw_u16(frame+30,yaw_raw_crc(frame,30));
}
/* Feedback at t[k] precedes u[k]. Store the mean applied input over the
 * PRECEDING log interval, not a decimated instantaneous PID output. */
static inline uint8_t yaw_raw_update(app_sentry_yaw_raw_t *s, uint8_t frame[YAW_RAW_SIZE],
    uint32_t now, uint8_t phase, uint8_t flags, uint8_t age, uint16_t dt_us,
    float wl, float ws, const float current[4])
{
    if (!s->initialized) {
        s->initialized=1; s->last_us=now; s->flags=flags; s->phase=phase;
        memcpy(s->previous,current,sizeof(s->previous)); return 0;
    }
    uint32_t dt=now-s->last_us; s->last_us=now;
    if (!dt || dt>2000U) flags |= 16U;
    if (s->phase!=phase) flags |= 64U;
    s->flags = (uint8_t)(((s->flags|flags)&~1U) | (s->flags&flags&1U));
    s->phase=phase;
    if (age>s->age) s->age=age;
    if (dt_us>s->max_dt) s->max_dt=dt_us;
    for(unsigned i=0;i<4;++i) s->sum[i] += s->previous[i]*(float)dt;
    memcpy(s->previous,current,sizeof(s->previous));
    s->span_us+=dt;
    /* Fixed number of 1 kHz ticks. Comparing elapsed_us with 5000 can turn
     * 4999 us timing jitter into an unwanted sixth tick and irregular logs. */
    if (++s->samples < SENTRY_YAW_ID_LOG_PERIOD_MS) return 0;
    s->samples = 0U;
    memset(frame,0,YAW_RAW_SIZE);
    frame[0]=0xA5; frame[1]=0x5A; frame[2]=2; frame[3]=phase;
    yaw_raw_u16(frame+4,s->sequence++);
    for(unsigned i=0;i<4;++i) frame[6+i]=(uint8_t)(now>>(8*i));
    yaw_raw_u16(frame+10,(uint16_t)yaw_raw_quantize(wl*1000,&s->flags));
    yaw_raw_u16(frame+12,(uint16_t)yaw_raw_quantize(ws*1000,&s->flags));
    for(unsigned i=0;i<4;++i)
        yaw_raw_u16(frame+14+2*i,(uint16_t)yaw_raw_quantize(s->sum[i]/s->span_us,&s->flags));
    frame[22]=s->flags; frame[23]=s->age;
    yaw_raw_u16(frame+24,s->max_dt);
    yaw_raw_u16(frame+26,yaw_raw_crc(frame,26));
    memset(s->sum,0,sizeof(s->sum)); s->span_us=0; s->age=0; s->max_dt=0; s->flags=flags;
    return 1;
}
#endif
