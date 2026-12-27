/**
 * @file    robot_cfg.h
 * @brief   车组编号与编译目标检查
 */
#ifndef ROBOT_CFG_H
#define ROBOT_CFG_H

#define ROBOT_HERO          0  // 沿用装甲车的 Keil 编号。
#define ROBOT_INFANTRY      1
#define ROBOT_SENTRY        2
#define ROBOT_NAVIGATION    3

#ifndef CURRENT_ROBOT
#error "Define CURRENT_ROBOT in the build target"
#elif CURRENT_ROBOT != ROBOT_HERO && CURRENT_ROBOT != ROBOT_INFANTRY && \
      CURRENT_ROBOT != ROBOT_SENTRY && CURRENT_ROBOT != ROBOT_NAVIGATION
#error "Unsupported CURRENT_ROBOT"
#else
/* 防止拼错的车组名称被预处理器当成 ROBOT_HERO。 */
enum { BNGU_ROBOT_ID = CURRENT_ROBOT };
#endif

#endif
