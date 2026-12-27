#ifndef APP_SENTRY_YAW_ESO_H
#define APP_SENTRY_YAW_ESO_H
#include <stdint.h>
/* z=[psi,qS,omegaL,qS_dot,dL,dS], d in rad/s^2; input in signed CAN units.
 * Discrete current observer: predict using previous applied input, then correct.
 * A/B/bias are exact ZOH of the six-state augmented nominal model. */
typedef struct {
    float a[6][6], b[6][2], bias[6], gain[6][2], g_inv[2][2];
    float compensation_gain, compensation_limit[2], disturbance_limit[2];
    float innovation_limit[2], slew_per_s;
    uint32_t warmup_cycles, ramp_cycles;
    uint8_t ready;
} app_sentry_yaw_eso_config_t;
typedef struct {
    float estimate[6], innovation[2], previous_input[2], compensation[2];
    float ramp;
    uint32_t last_us, cycles;
    uint8_t initialized, configured, active, fault, limited;
} app_sentry_yaw_eso_t;
void app_sentry_yaw_eso_reset(app_sentry_yaw_eso_t *s);
uint8_t app_sentry_yaw_eso_valid(const app_sentry_yaw_eso_config_t *c);
void app_sentry_yaw_eso_update(const app_sentry_yaw_eso_config_t *c,
    app_sentry_yaw_eso_t *s, const float physical_state[4], uint32_t now_us,
    uint8_t allow_compensation);
/* Called only after CAN submit. Rejection invalidates the prediction history. */
void app_sentry_yaw_eso_commit(app_sentry_yaw_eso_t *s, float large, float small,
    uint8_t accepted);
#endif
