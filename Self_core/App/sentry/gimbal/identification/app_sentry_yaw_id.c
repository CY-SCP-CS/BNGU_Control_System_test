#include "app_sentry_yaw_id.h"
#include "project_cfg.h"
#if SENTRY_YAW_ID_ENABLE
#include <math.h>

#define ID_PI 3.14159265358979323846f
#define ID_SETTLE_US (SENTRY_YAW_ID_SETTLE_MS*1000U)
#define ID_RUN_US (SENTRY_YAW_ID_RUN_MS*1000U)
#define ID_HOLD_US (SENTRY_YAW_ID_HOLD_MS*1000U)

static float angle_difference(float a, float b)
{
    return remainderf(a-b, 2.0f*ID_PI);
}

uint8_t app_sentry_yaw_id_active(const app_sentry_yaw_id_t *s)
{
    return s->phase == YAW_ID_SETTLE || s->phase == YAW_ID_RUN;
}

uint8_t app_sentry_yaw_id_holding(const app_sentry_yaw_id_t *s)
{
    return app_sentry_yaw_id_active(s)
        || (s->auto_step >= YAW_AUTO_L && s->auto_step <= YAW_AUTO_B_VALIDATE);
}

void app_sentry_yaw_id_abort(app_sentry_yaw_id_t *s, uint8_t reason)
{
    if (s->auto_step >= YAW_AUTO_L && s->auto_step <= YAW_AUTO_B_VALIDATE) {
        s->auto_step = YAW_AUTO_ABORT;
        s->phase = YAW_ID_ABORT;
    } else if (app_sentry_yaw_id_active(s)) s->phase = YAW_ID_ABORT;
    s->flags |= reason;
    s->excitation[0] = s->excitation[1] = 0.0f;
}

void app_sentry_yaw_id_auto(app_sentry_yaw_id_t *s, uint32_t now_us,
    uint8_t ready, float yaw, float pitch, float small_angle)
{
    if (s->auto_step == YAW_AUTO_DONE || s->auto_step == YAW_AUTO_ABORT) return;
    uint8_t valid = ready && isfinite(yaw) && isfinite(pitch) && isfinite(small_angle);
    if (s->auto_step == YAW_AUTO_WAIT) {
        if (!valid || fabsf(small_angle) > 20.0f*ID_PI/180.0f) {
            s->auto_waiting = 0U;
            return;
        }
        if (!s->auto_waiting) {
            s->auto_waiting = 1U;
            s->auto_since_us = now_us;
        }
        if ((uint32_t)(now_us-s->auto_since_us) < SENTRY_YAW_ID_AUTO_WAIT_MS*1000U) return;
        s->auto_step = YAW_AUTO_L;
    } else {
        if (!valid) { app_sentry_yaw_id_abort(s, YAW_ID_GUARD); return; }
        if (s->phase == YAW_ID_ABORT) { s->auto_step=YAW_AUTO_ABORT; return; }
        if (s->phase != YAW_ID_DONE) return;
        if ((uint32_t)(now_us-s->since_us) < SENTRY_YAW_ID_AUTO_GAP_MS*1000U) return;
        ++s->auto_step;
    }
    static const uint16_t seeds[4][2] = {
        {0xACE1U,0x1234U}, {0xBEEFU,0x2468U}, {0xACE1U,0x1357U}, {0x1D0FU,0xCAFEU}};
    uint8_t command = s->auto_step==YAW_AUTO_L ? 'L' : s->auto_step==YAW_AUTO_S ? 'S' : 'B';
    app_sentry_yaw_id_command(s, command, now_us, valid, yaw, pitch, small_angle);
    if (s->phase == YAW_ID_ABORT) { s->auto_step=YAW_AUTO_ABORT; return; }
    s->lfsr[0]=seeds[s->auto_step-1U][0];
    s->lfsr[1]=seeds[s->auto_step-1U][1];
    s->prbs_seed[0]=s->lfsr[0];
    s->prbs_seed[1]=s->lfsr[1];
}

void app_sentry_yaw_id_command(app_sentry_yaw_id_t *s, uint8_t command,
    uint32_t now_us, uint8_t ready, float yaw, float pitch, float small_angle)
{
    if (command == 'X') { app_sentry_yaw_id_abort(s, 0U); return; }
    if (command != 'L' && command != 'S' && command != 'B') return;
    if (app_sentry_yaw_id_active(s)) return; // no accidental restart mid-run
    if (!ready || !isfinite(yaw) || !isfinite(pitch) || !isfinite(small_angle)
        || !isfinite(SENTRY_YAW_ID_L_AMPLITUDE) || !isfinite(SENTRY_YAW_ID_S_AMPLITUDE)
        || SENTRY_YAW_ID_L_AMPLITUDE <= 0.0f || SENTRY_YAW_ID_L_AMPLITUDE > 2000.0f
        || SENTRY_YAW_ID_S_AMPLITUDE <= 0.0f || SENTRY_YAW_ID_S_AMPLITUDE > 2000.0f
        || fabsf(small_angle) > 20.0f*ID_PI/180.0f) {
        s->phase = YAW_ID_ABORT;
        s->flags |= YAW_ID_GUARD;
        return;
    }
    s->axes = command == 'L' ? 1U : command == 'S' ? 2U : 3U;
    s->phase = YAW_ID_SETTLE;
    s->flags = 0U;
    s->since_us = now_us;
    s->reference_yaw = yaw;
    s->reference_pitch = pitch;
    s->excitation[0] = s->excitation[1] = 0.0f;
    /* Distinct maximal-length 16-bit PRBS states, reproducible exogenous inputs. */
    s->lfsr[0] = 0xACE1U;
    s->lfsr[1] = 0x1234U;
    s->prbs_seed[0]=s->lfsr[0];
    s->prbs_seed[1]=s->lfsr[1];
}

static float prbs(uint16_t *state, float amplitude)
{
    uint16_t bit = (*state ^ (*state >> 2) ^ (*state >> 3) ^ (*state >> 5)) & 1U;
    *state = (uint16_t)((*state >> 1) | (bit << 15));
    return (*state & 1U) ? amplitude : -amplitude;
}

void app_sentry_yaw_id_tick(app_sentry_yaw_id_t *s, uint32_t now_us,
    uint8_t ready, float yaw, float small_angle, float yaw_rate, float small_rate)
{
    uint32_t dt = s->initialized ? (uint32_t)(now_us-s->last_us) : 1000U;
    s->last_us = now_us;
    s->elapsed_us += dt;
    s->dt_us = (float)dt;
    s->sequence = (s->sequence+1U) & 0xFFFFFFU;
    if (isfinite(yaw)) {
        if (s->initialized) s->unwrapped_yaw += angle_difference(yaw, s->previous_yaw);
        else s->unwrapped_yaw = yaw;
        s->previous_yaw = yaw;
    }
    s->initialized = 1U;
    s->flags = (s->flags & (YAW_ID_GUARD|YAW_ID_CAN_REJECT|YAW_ID_TIMING|YAW_ID_IO)) | (ready ? YAW_ID_READY : 0U);
    if (!app_sentry_yaw_id_active(s)) return;
    if (!ready || !isfinite(yaw) || !isfinite(small_angle) || !isfinite(yaw_rate)
        || !isfinite(small_rate) || fabsf(small_angle) > 30.0f*ID_PI/180.0f
        || fabsf(angle_difference(yaw, s->reference_yaw)) > 15.0f*ID_PI/180.0f
        || fabsf(yaw_rate) > 3.0f || fabsf(small_rate) > 4.0f) {
        app_sentry_yaw_id_abort(s, YAW_ID_GUARD); return;
    }
    if (dt < 500U || dt > 2000U) {
        app_sentry_yaw_id_abort(s, YAW_ID_TIMING); return;
    }
    uint32_t elapsed = now_us-s->since_us;
    if (s->phase == YAW_ID_SETTLE) {
        if (elapsed < ID_SETTLE_US) return;
        s->phase = YAW_ID_RUN;
        s->since_us = now_us;
        elapsed = 0U;
    }
    if (elapsed >= ID_RUN_US) {
        s->phase = YAW_ID_DONE;
        s->since_us = now_us; /* start the fixed rest interval */
        if (s->auto_step == YAW_AUTO_B_VALIDATE) s->auto_step=YAW_AUTO_DONE;
        s->excitation[0] = s->excitation[1] = 0.0f;
        return;
    }
    /* Update at each configured hold boundary, using MCU elapsed time. */
    if (elapsed == 0U || elapsed/ID_HOLD_US != (elapsed-dt)/ID_HOLD_US) {
        float polarity=1.0f;
#if SENTRY_YAW_ID_BALANCED_PRBS
        uint32_t chip=elapsed/ID_HOLD_US;
        if (chip % SENTRY_YAW_ID_PRBS_HALF_BITS == 0U) {
            s->lfsr[0]=s->prbs_seed[0];
            s->lfsr[1]=s->prbs_seed[1];
        }
        if ((chip/SENTRY_YAW_ID_PRBS_HALF_BITS)&1U) polarity=-1.0f;
#endif
        s->excitation[0] = (s->axes & 1U) ? polarity*prbs(&s->lfsr[0], SENTRY_YAW_ID_L_AMPLITUDE) : 0.0f;
        s->excitation[1] = (s->axes & 2U) ? polarity*prbs(&s->lfsr[1], SENTRY_YAW_ID_S_AMPLITUDE) : 0.0f;
    }
}

#endif
