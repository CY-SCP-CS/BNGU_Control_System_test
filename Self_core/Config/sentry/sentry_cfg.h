/**
 * @file    sentry_cfg.h
 * @brief   哨兵控制、实验与通信选项
 */
#ifndef SENTRY_CFG_H
#define SENTRY_CFG_H

#include "sentry_yaw_control_cfg.h"
#include "sentry_yaw_experiment_cfg.h"

#ifndef SENTRY_CAN_TEST_ENABLE
#define SENTRY_CAN_TEST_ENABLE 0U // 0=关闭，1=每 100 ms 发送一次 0x300 测试帧。
#endif

#endif
