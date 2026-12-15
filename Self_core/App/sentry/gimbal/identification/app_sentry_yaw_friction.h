#ifndef APP_SENTRY_YAW_FRICTION_H
#define APP_SENTRY_YAW_FRICTION_H
#include "app_sentry_yaw_id.h"
#include <math.h>
/* One-shot, boot uptime >=10s automatically starts. stage=1 L+,2 L-,3 S+,4 S-. part=0 settle,
 * 1 ramp up,2 ramp down,3 rest,4 bounded motion hold. CAN units, not amperes. */
#define YAW_FRICTION_L_MAX 1500.f
#define YAW_FRICTION_S_MAX 900.f
#define YAW_FRICTION_CONFIRM_RAD .017453293f /* 1 degree minimum */
#define YAW_FRICTION_TARGET_RAD .02617994f /* reduce by 1.5deg; leave braking margin */
#define YAW_FRICTION_DOWN_US 100000U
typedef struct {
    uint32_t since, last, moving_since, noise_since;
    float origin[2], yaw_origin, peak, command, moving_origin;
    float noise_min[2],noise_max[2],noise_span[2],confirm_rad;
    uint8_t stage, part, initialized, moving, auto_attempted, noise_initialized;
    float noise_history[26][2];
    uint8_t noise_count,noise_head,fault;
} yaw_friction_t;
static inline void yaw_friction_tick(yaw_friction_t *f,app_sentry_yaw_id_t *s,
    uint8_t request,uint32_t now,uint8_t ready,float yaw,float pitch,
    float ql,float qs,float wl,float ws)
{
    uint32_t dt=f->initialized ? now-f->last : 1000U;
    f->initialized=1;f->last=now;
    s->last_us=now;s->dt_us=(float)dt;s->sequence++;s->elapsed_us+=dt;
    s->flags=(s->flags&~YAW_ID_READY)|(ready?YAW_ID_READY:0);
    if (s->phase==YAW_ID_IDLE && ready) s->flags=YAW_ID_READY;
    if (request==2) { s->phase=YAW_ID_ABORT;s->auto_step=YAW_AUTO_ABORT;f->fault=8; }
    if ((s->phase==YAW_ID_IDLE || (s->phase==YAW_ID_SETTLE && f->part==0))
        && ready && isfinite(ql) && isfinite(qs)) {
        float values[2]={ql,qs};
        if (!f->noise_initialized || now-f->noise_since>=20000U) {
            f->noise_initialized=1;f->noise_since=now;
            for(unsigned i=0;i<2;++i) f->noise_history[f->noise_head][i]=values[i];
            f->noise_head=(uint8_t)((f->noise_head+1U)%26U);
            if(f->noise_count<26)++f->noise_count;
            for(unsigned i=0;i<2;++i) {
                float low=0,high=0;
                for(unsigned j=0;j<f->noise_count;++j) {
                    float delta=remainderf(f->noise_history[j][i]-values[i],6.2831853f);
                    low=fminf(low,delta);high=fmaxf(high,delta);
                }
                f->noise_span[i]=high-low;
            }
        }
    }
    /* No Watch start required or accepted: one automatic attempt at 10s uptime.
     * If feedback/ESTOP is invalid then, latch ABORT rather than starting later. */
    request=0;
    if (s->phase==YAW_ID_IDLE && !f->auto_attempted && now>=10000000U) {
        /* Startup centering motion is not sensor noise. Wait at most 5s for
         * a full recent 0.5s window with <=3 encoder counts on BOTH joints. */
        uint8_t stable=f->noise_count==26 && f->noise_span[0]<=.0023011f && f->noise_span[1]<=.0023011f;
        if(!ready || stable || now>=15000000U) {
            f->auto_attempted=1;request=1;
            if(ready && !stable)f->fault=6;
        }
    }
    if (request==1 && s->phase==YAW_ID_IDLE) {
        if (!ready || !isfinite(qs) || fabsf(qs)>.349066f || f->fault==6) {
            if(!f->fault)f->fault=1;
            s->phase=YAW_ID_ABORT;s->auto_step=YAW_AUTO_ABORT;s->flags|=YAW_ID_GUARD;
        } else {f->stage=1;f->part=1;f->since=now;f->origin[0]=ql;f->origin[1]=qs;
            f->yaw_origin=yaw;s->reference_yaw=yaw;s->reference_pitch=pitch;
            s->phase=YAW_ID_RUN;s->auto_step=1;s->flags=YAW_ID_READY;}
    }
    f->command=0;s->excitation[0]=s->excitation[1]=0;
    if (s->phase==YAW_ID_ABORT || s->phase==YAW_ID_DONE || !f->stage) return;
    if (!ready || !isfinite(ql)||!isfinite(qs)||!isfinite(yaw)||!isfinite(pitch)
        ||!isfinite(wl)||!isfinite(ws)||dt<500||dt>2000
        ||fabsf(qs)>.523599f||fabsf(remainderf(yaw-f->yaw_origin,6.2831853f))>.0872665f
        ||fabsf(wl)>.5f||fabsf(ws)>.5f
        ||fabsf(remainderf(ql-f->origin[0],6.2831853f))>.05236f
        ||fabsf(remainderf(qs-f->origin[1],6.2831853f))>.05236f) {
        s->flags|=(dt<500||dt>2000)?YAW_ID_TIMING:YAW_ID_GUARD;
        f->fault=!ready?2:(dt<500||dt>2000)?3:
            (!isfinite(ql)||!isfinite(qs)||!isfinite(yaw)||!isfinite(pitch)||!isfinite(wl)||!isfinite(ws))?9:
            (fabsf(wl)>.5f||fabsf(ws)>.5f)?5:4;
        s->phase=YAW_ID_ABORT;s->auto_step=YAW_AUTO_ABORT;return;
    }
    uint32_t elapsed=now-f->since;unsigned axis=f->stage>2;
    float sign=(f->stage&1)?1.f:-1.f;
    if (f->part==0 && elapsed>=2000000U) {
        f->part=1;f->since=now;elapsed=0;s->phase=YAW_ID_RUN;
    }
    if (f->part==1) {
        float amplitude=axis?YAW_FRICTION_S_MAX:YAW_FRICTION_L_MAX;
        f->command=sign*amplitude*fminf(elapsed/4000000.f,1.f);
        float delta=remainderf((axis?qs:ql)-f->origin[axis],6.2831853f);
        f->confirm_rad=fmaxf(YAW_FRICTION_CONFIRM_RAD,3.f*f->noise_span[axis]);
        if (f->confirm_rad>.02617994f || sign*delta<-.008726647f) {
            f->fault=f->confirm_rad>.02617994f?6:7;
            s->phase=YAW_ID_ABORT;s->auto_step=YAW_AUTO_ABORT;s->flags|=YAW_ID_GUARD;f->command=0;return;
        }
        if (sign*delta>=f->confirm_rad) {
            if (!f->moving) {f->moving=1;f->moving_since=now;f->moving_origin=delta;}
        } else f->moving=0;
        if (f->moving && now-f->moving_since>=100000U
            && sign*(delta-f->moving_origin)>=2.f*6.2831853f/8192.f) {
            f->peak=fabsf(f->command);f->part=4;f->since=now;
        } else if(elapsed>=4000000U || fabsf(delta)>=YAW_FRICTION_TARGET_RAD) {
            f->peak=fabsf(f->command);f->part=2;f->since=now;
        }
    } else if(f->part==4) {
        f->command=sign*f->peak;
        float delta=remainderf((axis?qs:ql)-f->origin[axis],6.2831853f);
        if(elapsed>=100000U || fabsf(delta)>=YAW_FRICTION_TARGET_RAD) {f->part=2;f->since=now;}
    } else if (f->part==2) {
        f->command=sign*f->peak*fmaxf(0.f,1.f-elapsed/(float)YAW_FRICTION_DOWN_US);
        if (elapsed>=YAW_FRICTION_DOWN_US) {f->command=0;f->part=3;f->since=now;s->phase=YAW_ID_SETTLE;}
    } else if (f->part==3 && elapsed>=2000000U) {
        if (++f->stage>4) {s->phase=YAW_ID_DONE;s->auto_step=YAW_AUTO_DONE;return;}
        f->part=0;f->moving=0;f->since=now;f->origin[0]=ql;f->origin[1]=qs;
        f->noise_count=0;f->noise_initialized=0;
        f->yaw_origin=yaw;s->reference_yaw=yaw;s->reference_pitch=pitch;s->auto_step=f->stage;
    }
    s->axes=axis?2:1;s->excitation[axis]=f->command;
}
#endif
