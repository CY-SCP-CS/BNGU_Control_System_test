/* Experiments only. All disabled by default. */
#ifndef SENTRY_YAW_EXPERIMENT_CFG_H
#define SENTRY_YAW_EXPERIMENT_CFG_H
// 临时串口连通性测试：1=USART1 每100ms仅发送原始字节00 11；0=恢复正常遥测/辨识。
#ifndef SENTRY_UART1_TX_TEST_ENABLE
#define SENTRY_UART1_TX_TEST_ENABLE 0U
#endif

// 辨识固件：CubeMX波特率 / 自动模式32字节整数包（含双编码器角度）/ 100 Hz。
#ifndef SENTRY_YAW_FRICTION_ENABLE
#define SENTRY_YAW_FRICTION_ENABLE 0U
#endif
#ifndef SENTRY_YAW_ID_ENABLE
#define SENTRY_YAW_ID_ENABLE 0U
#endif
/* 1=28-byte fixed-point CRC packets, uses CubeMX UART baud; 0=legacy VOFA. */
#ifndef SENTRY_YAW_ID_RAW
#define SENTRY_YAW_ID_RAW SENTRY_YAW_FRICTION_ENABLE
#endif
// 单向自动辨识：就绪连续20s后，依次执行L/S/B训练/B验证，仅运行一轮。
#ifndef SENTRY_YAW_ID_AUTO_ENABLE
#define SENTRY_YAW_ID_AUTO_ENABLE SENTRY_YAW_FRICTION_ENABLE
#endif
#ifndef SENTRY_YAW_ID_ENCODER_LOG_ENABLE
#define SENTRY_YAW_ID_ENCODER_LOG_ENABLE SENTRY_YAW_FRICTION_ENABLE
#endif
#if SENTRY_YAW_FRICTION_ENABLE && (!SENTRY_YAW_ID_ENABLE || !SENTRY_YAW_ID_RAW || !SENTRY_YAW_ID_AUTO_ENABLE || !SENTRY_YAW_ID_ENCODER_LOG_ENABLE)
#error "Friction mode requires ID, RAW, AUTO and encoder logging; disable FRICTION for legacy modes"
#endif
#if SENTRY_YAW_FRICTION_ENABLE && SENTRY_UART1_TX_TEST_ENABLE
#error "Disable UART byte test before enabling friction telemetry"
#endif
#ifndef SENTRY_YAW_ID_HOLD_MS
#define SENTRY_YAW_ID_HOLD_MS 50U
#endif
#if SENTRY_YAW_ID_HOLD_MS < 20 || SENTRY_YAW_ID_HOLD_MS > 200
#error "PRBS hold time must be 20..200 ms"
#endif
#ifndef SENTRY_YAW_ID_AUTO_WAIT_MS
#define SENTRY_YAW_ID_AUTO_WAIT_MS 20000U
#endif
#ifndef SENTRY_YAW_ID_SETTLE_MS
#define SENTRY_YAW_ID_SETTLE_MS     2000U
#endif
#ifndef SENTRY_YAW_ID_RUN_MS
#define SENTRY_YAW_ID_RUN_MS       30000U
#endif
#ifndef SENTRY_YAW_ID_AUTO_GAP_MS
#define SENTRY_YAW_ID_AUTO_GAP_MS   5000U
#endif
#if SENTRY_YAW_ID_AUTO_ENABLE != 0 && SENTRY_YAW_ID_AUTO_ENABLE != 1
#error "Automatic identification switch must be 0 or 1"
#endif
#if SENTRY_YAW_ID_AUTO_WAIT_MS < 1000 || SENTRY_YAW_ID_AUTO_WAIT_MS > 120000 || SENTRY_YAW_ID_SETTLE_MS < 1000 || SENTRY_YAW_ID_SETTLE_MS > 10000 || SENTRY_YAW_ID_RUN_MS < 10000 || SENTRY_YAW_ID_RUN_MS > 120000 || SENTRY_YAW_ID_AUTO_GAP_MS < 1000 || SENTRY_YAW_ID_AUTO_GAP_MS > 30000
#error "Unsupported identification timing"
#endif
#if SENTRY_YAW_ID_ENABLE && SENTRY_YAW_ID_AUTO_ENABLE && !SENTRY_YAW_ID_RAW
#error "Automatic yaw identification requires the fixed-point raw protocol"
#endif
#ifndef SENTRY_YAW_ID_LOG_PERIOD_MS
#define SENTRY_YAW_ID_LOG_PERIOD_MS (SENTRY_YAW_FRICTION_ENABLE ? 20U : 10U)
#endif
#if SENTRY_YAW_ID_LOG_PERIOD_MS < 5 || SENTRY_YAW_ID_LOG_PERIOD_MS > 20
#error "Identification logging period must be 5..20 ms"
#endif
#if SENTRY_YAW_ID_ENABLE && SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
#error "Keep ESO disabled in identification firmware"
#endif
#ifndef SENTRY_YAW_ID_L_AMPLITUDE
#define SENTRY_YAW_ID_L_AMPLITUDE 1000.0f
#endif
#ifndef SENTRY_YAW_ID_S_AMPLITUDE
#define SENTRY_YAW_ID_S_AMPLITUDE 600.0f
#endif
#if SENTRY_YAW_ID_ENABLE && (CURRENT_BOARD != BOARD_GIMBAL || CURRENT_ROBOT != ROBOT_SENTRY || SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID)
#error "Yaw identification requires sentry gimbal board and the baseline PID algorithm"
#endif


#if (SENTRY_YAW_ID_ENABLE || SENTRY_UART1_TX_TEST_ENABLE) && (CURRENT_BOARD != BOARD_GIMBAL || CURRENT_ROBOT != ROBOT_SENTRY)
#error "Yaw experiments require sentry gimbal"
#endif
#endif
