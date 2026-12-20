/** Feedback-only, provisional power model. Not a power limiter. */
#ifndef APP_SENTRY_POWER_MODEL_H
#define APP_SENTRY_POWER_MODEL_H
#include "lib_typedef.h"
#include <string.h>

typedef struct { float a, b, c; } app_sentry_power_coeffs_t;
typedef struct {
    app_sentry_power_coeffs_t drive, steer;
    float idle_w;
    float drive_feedback_a_per_lsb, steer_feedback_a_per_lsb;
    uint8_t feedback_current_scale_confirmed;
    uint8_t coefficients_calibrated;
    uint8_t measured_scope_confirmed;
} app_sentry_power_model_config_t;

/* Drive: supplied reference coefficients. Steer: rough Kt/R seed, not a fit.
 * In particular b=1.8 is only an effective-loss placeholder based on phase R;
 * phase/dq current conventions may require a different coefficient. c=0 is unknown.
 * The current scale of FEEDBACK must be checked on the actual firmware.
 */
#define APP_SENTRY_POWER_MODEL_DEFAULT_CONFIG { \
    {0.01914f, 0.08948f, 1.549e-5f}, \
    {0.741f, 1.8f, 0.0f}, \
    4.708f, 20.0f/16384.0f, 3.0f/16384.0f, 0U, 0U, 0U }

typedef struct {
    /* Motor order matches chassis CAN slots: right drive, left drive, left/right steer. */
    int16_t raw_current[4], rotor_rpm[4];
    float current_a[4], rotor_rad_s[4], motor_power_w[4];
    /* features[group][term]: group 0 drive / 1 steer; terms max(0,I*w), I^2, w^2. */
    float features[2][3];
    float drive_w, steer_w, idle_w, total_w;
    float measured_raw_w, model_minus_measured_w, estimated_over_limit_w;
    uint8_t calculation_ok, inputs_seen, meter_seen, comparison_ready, calibrated;
} app_sentry_power_model_result_t;

/* Bitwise finite check also works with the project's finite-math optimization. */
static inline uint8_t app_sentry_power_float_finite(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}

static inline void app_sentry_power_model_evaluate(
    const app_sentry_power_model_config_t *config,
    const int16_t current_raw[4], const int16_t rotor_rpm[4],
    uint8_t motor_seen_mask, float measured_w, uint8_t meter_seen,
    float limit_w, app_sentry_power_model_result_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!config || !current_raw || !rotor_rpm) return;
    if (!app_sentry_power_float_finite(config->idle_w) || config->idle_w < 0.0f
        || !app_sentry_power_float_finite(config->drive_feedback_a_per_lsb)
        || config->drive_feedback_a_per_lsb <= 0.0f
        || !app_sentry_power_float_finite(config->steer_feedback_a_per_lsb)
        || config->steer_feedback_a_per_lsb <= 0.0f) return;
    for (unsigned i=0;i<4U;++i) {
        const unsigned group = i < 2U ? 0U : 1U;
        const app_sentry_power_coeffs_t *c = group == 0U ? &config->drive : &config->steer;
        const float scale = group == 0U ? config->drive_feedback_a_per_lsb : config->steer_feedback_a_per_lsb;
        if (!app_sentry_power_float_finite(c->a) || !app_sentry_power_float_finite(c->b)
            || !app_sentry_power_float_finite(c->c) || c->a<0 || c->b<0 || c->c<0) return;
        const float current = (float)current_raw[i] * scale;
        const float omega = (float)rotor_rpm[i] * 0.10471975511965977f;
        const float work = current * omega;
        const float positive_work = work > 0.0f ? work : 0.0f;
        out->raw_current[i] = current_raw[i]; out->rotor_rpm[i] = rotor_rpm[i];
        out->current_a[i] = current; out->rotor_rad_s[i] = omega;
        out->features[group][0] += positive_work;
        out->features[group][1] += current*current;
        out->features[group][2] += omega*omega;
        out->motor_power_w[i] = c->a*positive_work + c->b*current*current + c->c*omega*omega;
        if (group == 0U) out->drive_w += out->motor_power_w[i];
        else out->steer_w += out->motor_power_w[i];
    }
    out->idle_w = config->idle_w;
    out->total_w = out->idle_w + out->drive_w + out->steer_w;
    out->calculation_ok = app_sentry_power_float_finite(out->total_w);
    out->inputs_seen = (motor_seen_mask & 0x0fU) == 0x0fU;
    out->meter_seen = meter_seen && app_sentry_power_float_finite(measured_w);
    out->measured_raw_w = out->meter_seen ? measured_w : 0.0f;
    out->comparison_ready = out->calculation_ok && out->inputs_seen && out->meter_seen
        && config->measured_scope_confirmed;
    /* Comparison is a provisional arithmetic difference until scope is confirmed. */
    out->model_minus_measured_w = out->total_w - out->measured_raw_w;
    if (app_sentry_power_float_finite(limit_w) && limit_w > 0.0f && out->total_w > limit_w)
        out->estimated_over_limit_w = out->total_w - limit_w;
    out->calibrated = out->calculation_ok && config->feedback_current_scale_confirmed
        && config->coefficients_calibrated && config->measured_scope_confirmed;
}
#endif
