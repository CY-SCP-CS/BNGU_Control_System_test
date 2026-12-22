#ifndef APP_SENTRY_YAW_ID_H
#define APP_SENTRY_YAW_ID_H
#include <stdint.h>

enum { YAW_ID_IDLE=0, YAW_ID_SETTLE=1, YAW_ID_RUN=2, YAW_ID_DONE=3, YAW_ID_ABORT=4 };
enum { YAW_AUTO_WAIT=0, YAW_AUTO_L=1, YAW_AUTO_S=2, YAW_AUTO_B_TRAIN=3,
       YAW_AUTO_B_VALIDATE=4, YAW_AUTO_DONE=5, YAW_AUTO_ABORT=6 };
enum { YAW_ID_READY=1, YAW_ID_CLIPPED=2, YAW_ID_GUARD=4,
       YAW_ID_CAN_REJECT=8, YAW_ID_TIMING=16, YAW_ID_IO=32 };
typedef struct {
    uint32_t since_us, last_us, elapsed_us, sequence, tx_drops;
    uint32_t auto_since_us;
    uint16_t lfsr[2];
    uint16_t prbs_seed[2];
    uint8_t phase, axes, flags, initialized;
    uint8_t auto_step, auto_waiting;
    float reference_yaw, reference_pitch, previous_yaw, unwrapped_yaw;
    float excitation[2], baseline[2], dt_us;
} app_sentry_yaw_id_t;

/* All state mutations run in the 1 kHz control context. */
void app_sentry_yaw_id_command(app_sentry_yaw_id_t *s, uint8_t command,
    uint32_t now_us, uint8_t ready, float yaw, float pitch, float small_angle);
void app_sentry_yaw_id_tick(app_sentry_yaw_id_t *s, uint32_t now_us,
    uint8_t ready, float yaw, float small_angle, float yaw_rate, float small_rate);
void app_sentry_yaw_id_abort(app_sentry_yaw_id_t *s, uint8_t reason);
uint8_t app_sentry_yaw_id_active(const app_sentry_yaw_id_t *s);
uint8_t app_sentry_yaw_id_holding(const app_sentry_yaw_id_t *s);
void app_sentry_yaw_id_auto(app_sentry_yaw_id_t *s, uint32_t now_us,
    uint8_t ready, float yaw, float pitch, float small_angle);
#endif
