#include "app_sentry_yaw_eso.h"
#include <math.h>
#include <string.h>
#define ESO_TWO_PI 6.2831853071795864769f
static float clip(float x, float lim) { return fminf(fmaxf(x, -lim), lim); }
void app_sentry_yaw_eso_reset(app_sentry_yaw_eso_t *s) { memset(s, 0, sizeof(*s)); }
uint8_t app_sentry_yaw_eso_valid(const app_sentry_yaw_eso_config_t *c)
{
    if (!c->ready || !c->warmup_cycles || !c->ramp_cycles
        || !isfinite(c->slew_per_s) || c->slew_per_s <= 0
        || !isfinite(c->compensation_gain) || c->compensation_gain < 0 || c->compensation_gain > 1) return 0;
    for (unsigned i=0; i<6; ++i) {
        if (!isfinite(c->bias[i])) return 0;
        for (unsigned j=0; j<6; ++j) if (!isfinite(c->a[i][j])) return 0;
        for (unsigned j=0; j<2; ++j)
            if (!isfinite(c->b[i][j]) || !isfinite(c->gain[i][j])) return 0;
    }
    for (unsigned i=0; i<2; ++i) {
        if (!isfinite(c->compensation_limit[i]) || c->compensation_limit[i] <= 0
            || !isfinite(c->disturbance_limit[i]) || c->disturbance_limit[i] <= 0
            || !isfinite(c->innovation_limit[i]) || c->innovation_limit[i] <= 0) return 0;
        for (unsigned j=0; j<2; ++j) if (!isfinite(c->g_inv[i][j])) return 0;
    }
    return 1;
}
static void fault(app_sentry_yaw_eso_t *s)
{
    app_sentry_yaw_eso_reset(s);
    s->fault = 1;
}
void app_sentry_yaw_eso_update(const app_sentry_yaw_eso_config_t *c,
    app_sentry_yaw_eso_t *s, const float p[4], uint32_t now, uint8_t allow)
{
    if (!app_sentry_yaw_eso_valid(c)) { app_sentry_yaw_eso_reset(s); return; }
    s->configured = 1;
    for (unsigned i=0; i<4; ++i) if (!isfinite(p[i])) { fault(s); return; }
    if (!s->initialized) {
        memcpy(s->estimate, p, 4*sizeof(float));
        s->last_us = now;
        s->initialized = 1;
        s->fault = 0;
        return;
    }
    uint32_t dt_us = now-s->last_us;
    s->last_us = now;
    /* Fixed 1 ms matrices: large timing deviations require reinitialization. */
    if (dt_us < 800 || dt_us > 1200) { fault(s); return; }
    float predicted[6] = {0}, corrected[6];
    for (unsigned i=0; i<6; ++i) {
        predicted[i] = c->bias[i];
        for (unsigned j=0; j<6; ++j) predicted[i] += c->a[i][j]*s->estimate[j];
        for (unsigned j=0; j<2; ++j) predicted[i] += c->b[i][j]*s->previous_input[j];
    }
    s->innovation[0] = remainderf(p[0]-predicted[0], ESO_TWO_PI);
    s->innovation[1] = p[1]-predicted[1];
    for (unsigned i=0; i<2; ++i)
        if (!isfinite(s->innovation[i]) || fabsf(s->innovation[i]) > c->innovation_limit[i]) {
            fault(s); return;
        }
    for (unsigned i=0; i<6; ++i) {
        corrected[i] = predicted[i];
        for (unsigned j=0; j<2; ++j) corrected[i] += c->gain[i][j]*s->innovation[j];
        if (!isfinite(corrected[i])) { fault(s); return; }
    }
    corrected[0] = remainderf(corrected[0], ESO_TWO_PI);
    for (unsigned i=0; i<2; ++i)
        if (fabsf(corrected[4+i]) > c->disturbance_limit[i]) { fault(s); return; }
    memcpy(s->estimate, corrected, sizeof(corrected));
    if (s->cycles < c->warmup_cycles) ++s->cycles;
    float dt = dt_us*1e-6f;
    float target_ramp = allow && s->cycles >= c->warmup_cycles ? 1.0f : 0.0f;
    s->ramp += clip(target_ramp-s->ramp, 1.0f/c->ramp_cycles);
    s->limited = 0;
    for (unsigned i=0; i<2; ++i) {
        float raw = 0;
        for (unsigned j=0; j<2; ++j) raw -= c->g_inv[i][j]*s->estimate[4+j];
        raw *= c->compensation_gain*s->ramp;
        if (!isfinite(raw)) { fault(s); return; }
        float target = clip(raw, c->compensation_limit[i]);
        float delta = target-s->compensation[i];
        float step = clip(delta, c->slew_per_s*dt);
        s->limited |= target != raw || step != delta;
        s->compensation[i] += step;
    }
    s->active = s->ramp > 0 && c->compensation_gain > 0;
    s->fault = 0;
}
void app_sentry_yaw_eso_commit(app_sentry_yaw_eso_t *s, float large, float small, uint8_t accepted)
{
    if (!accepted || !isfinite(large) || !isfinite(small)) { fault(s); return; }
    s->previous_input[0] = large;
    s->previous_input[1] = small;
}
