/**
 * @file    sentry_yaw_control_cfg.h
 * @brief   哨兵双 yaw 内环、状态估计和参考规划选择。
 * @note    仅观测模式保留原控制输出，调试量见 app_sentry_gimbal_debug。
 */
#ifndef SENTRY_YAW_CONTROL_CFG_H
#define SENTRY_YAW_CONTROL_CFG_H
// ========== 1 kHz 内环：PID / LQR / LQI ==========
#define SENTRY_YAW_ALGO_PID 0
#define SENTRY_YAW_ALGO_LQR 1
#define SENTRY_YAW_ALGO_LQI 2
#ifndef SENTRY_YAW_ALGORITHM
#define SENTRY_YAW_ALGORITHM SENTRY_YAW_ALGO_PID
#endif
#ifndef SENTRY_YAW_LQ_L_LIMIT
#define SENTRY_YAW_LQ_L_LIMIT 16384U
#endif
#ifndef SENTRY_YAW_LQ_S_LIMIT
#define SENTRY_YAW_LQ_S_LIMIT 16384U
#endif
#if SENTRY_YAW_LQ_L_LIMIT < 1 || SENTRY_YAW_LQ_L_LIMIT > 16384 || SENTRY_YAW_LQ_S_LIMIT < 1 || SENTRY_YAW_LQ_S_LIMIT > 16384
#error "Unsupported LQ trial output limit"
#endif
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID && SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_LQR && SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_LQI
#error "Unsupported SENTRY_YAW_ALGORITHM"
#endif

// ========== 可选状态估计和外层参考规划 ==========
#define SENTRY_YAW_OFF     0
#define SENTRY_YAW_OBSERVE 1 // 仅计算和记录，不修改内环输入。
#define SENTRY_YAW_APPLY   2 // 通过有效性检查后接入内环。
#ifndef SENTRY_YAW_KF_MODE
#define SENTRY_YAW_KF_MODE SENTRY_YAW_OFF // 1 kHz 视线与小关节角度、速度估计。
#endif
#ifndef SENTRY_YAW_TINYMPC_MODE
#define SENTRY_YAW_TINYMPC_MODE SENTRY_YAW_OFF // 主循环分次求解，内环仍为 LQR。
#endif
#ifndef SENTRY_YAW_TINYMPC_HZ
#define SENTRY_YAW_TINYMPC_HZ 100 // 可选 100 / 200，预测时域均为 100 ms。
#endif
#ifndef SENTRY_YAW_TINYMPC_MAX_ITER
#define SENTRY_YAW_TINYMPC_MAX_ITER 20 // 每次规划的迭代上限。
#endif
#if SENTRY_YAW_KF_MODE < 0 || SENTRY_YAW_KF_MODE > 2 || SENTRY_YAW_TINYMPC_MODE < 0 || SENTRY_YAW_TINYMPC_MODE > 2
#error "Unsupported yaw KF or TinyMPC mode"
#endif
#if CURRENT_BOARD == BOARD_GIMBAL && CURRENT_ROBOT == ROBOT_SENTRY
#define SENTRY_YAW_KF_ENABLED (SENTRY_YAW_KF_MODE != SENTRY_YAW_OFF)
#define SENTRY_YAW_MPC_ENABLED (SENTRY_YAW_TINYMPC_MODE != SENTRY_YAW_OFF)
#else
#define SENTRY_YAW_KF_ENABLED 0
#define SENTRY_YAW_MPC_ENABLED 0
#endif
#if SENTRY_YAW_KF_ENABLED && SENTRY_YAW_ALGORITHM == SENTRY_YAW_ALGO_PID
#error "Yaw KF requires LQR or LQI"
#endif
#if SENTRY_YAW_MPC_ENABLED
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_LQR
#error "TinyMPC reference model requires the LQR inner loop"
#endif
#if SENTRY_YAW_TINYMPC_HZ != 100 && SENTRY_YAW_TINYMPC_HZ != 200
#error "TinyMPC supports 100 or 200 Hz"
#endif
#if SENTRY_YAW_TINYMPC_MAX_ITER < 1 || SENTRY_YAW_TINYMPC_MAX_ITER > 100
#error "TinyMPC iteration limit must be in [1,100]"
#endif
#endif

// ========== 可选扩张状态观测器 ==========
#define SENTRY_YAW_ESO_OFF 0
#define SENTRY_YAW_ESO_OBSERVE 1
#define SENTRY_YAW_ESO_COMPENSATE 2
#ifndef SENTRY_YAW_ESO_MODE
#if CURRENT_BOARD == BOARD_GIMBAL && CURRENT_ROBOT == ROBOT_SENTRY
#define SENTRY_YAW_ESO_MODE SENTRY_YAW_ESO_OBSERVE
#else
#define SENTRY_YAW_ESO_MODE SENTRY_YAW_ESO_OFF
#endif
#endif
#if SENTRY_YAW_ESO_MODE < 0 || SENTRY_YAW_ESO_MODE > 2
#error "Unsupported SENTRY_YAW_ESO_MODE"
#endif
#if SENTRY_YAW_ESO_MODE == SENTRY_YAW_ESO_COMPENSATE && SENTRY_YAW_ALGORITHM == SENTRY_YAW_ALGO_PID
#error "Coupled ESO compensation requires LQR or LQI"
#endif
#endif
