#include "app_sentry_yaw_eso.h"
#include "app_sentry_yaw_eso_config.h"
#include "app_sentry_yaw_lq.h"
#include "app_sentry_yaw_lq_trial_config.h"

const app_sentry_yaw_eso_config_t *nominal_model(void) { return &s_yaw_eso_config; }
const app_sentry_yaw_lq_config_t *baseline(void) { return &s_yaw_lq_config; }
