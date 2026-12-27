/**
 * @file    project_cfg.h
 * @brief   工程配置入口，板型和车组由 CMake 预设或 Keil Target 指定
 */
#ifndef PROJECT_CFG_H
#define PROJECT_CFG_H

#include "Config/board_cfg.h"
#include "Config/robot_cfg.h"
#include "Config/algorithm_cfg.h"

#if CURRENT_ROBOT == ROBOT_SENTRY
#include "Config/sentry/sentry_cfg.h"
#elif CURRENT_ROBOT == ROBOT_HERO
#include "Config/armored/armored_cfg.h"
#elif CURRENT_ROBOT == ROBOT_NAVIGATION
#include "Config/navigation/navigation_cfg.h"
#endif

#endif
