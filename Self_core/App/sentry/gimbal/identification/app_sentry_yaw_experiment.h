#ifndef APP_SENTRY_YAW_EXPERIMENT_H
#define APP_SENTRY_YAW_EXPERIMENT_H
#include "../app_sentry_gimbal.h"
#if SENTRY_YAW_ID_ENABLE
#include "app_sentry_yaw_id.h"
typedef struct {
    const app_sentry_gimbal_motor_state_t *motor;
    const app_sentry_gimbal_pose_t *pose;
    const app_sentry_gimbal_sampling_t *sampling;
    const app_sentry_gimbal_command_state_t *command;
    const app_sentry_gimbal_startup_t *startup;
} yaw_experiment_context_t;
extern app_sentry_yaw_id_t app_sentry_yaw_experiment_state;
#if SENTRY_YAW_FRICTION_ENABLE
extern volatile uint8_t sentry_yaw_friction_request;
#endif
void app_sentry_yaw_experiment_init(void);
void app_sentry_yaw_experiment_prepare(const yaw_experiment_context_t *,const app_gimbal_dbus_input_t *,uint8_t);
void app_sentry_yaw_experiment_send(const yaw_experiment_context_t *,uint8_t);
#endif
#endif
