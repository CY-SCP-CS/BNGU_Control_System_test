/**
 * @file    board_cfg.h
 * @brief   主板编号与编译目标检查
 */
#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#define BOARD_CHASSIS       0
#define BOARD_GIMBAL        1

#ifndef CURRENT_BOARD
#error "Define CURRENT_BOARD in the build target"
#elif CURRENT_BOARD != BOARD_CHASSIS && CURRENT_BOARD != BOARD_GIMBAL
#error "Unsupported CURRENT_BOARD"
#else
/* 预处理器会把拼错的标识符当作 0，交给编译器再检查一次。 */
enum { BNGU_BOARD_ID = CURRENT_BOARD };
#endif

#endif
