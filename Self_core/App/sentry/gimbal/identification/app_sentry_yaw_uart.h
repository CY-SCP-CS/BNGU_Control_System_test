#ifndef APP_SENTRY_YAW_UART_H
#define APP_SENTRY_YAW_UART_H
#include "project_cfg.h"
#include "drv_vofa.h"
#define YAW_EXPERIMENT_CHANNEL_COUNT 24U
#define YAW_EXPERIMENT_FRAME_SIZE (YAW_EXPERIMENT_CHANNEL_COUNT*sizeof(float)+4U)
#if SENTRY_YAW_ID_ENABLE || SENTRY_UART1_TX_TEST_ENABLE
void yaw_experiment_uart_init(void);
drv_vofa_status_t yaw_experiment_uart_send(const float *data);
#endif
#if SENTRY_UART1_TX_TEST_ENABLE
void yaw_experiment_uart_test_1khz(void);
#endif
#if SENTRY_YAW_ID_ENABLE
typedef struct {
    uint32_t rx_bytes,rx_lines,commands,pings,uart_errors,last_uart_error,rx_arm_failures;
    uint8_t last_command,last_rx_byte;
} yaw_experiment_uart_debug_t;
extern volatile yaw_experiment_uart_debug_t yaw_experiment_uart_debug;
uint8_t yaw_experiment_uart_take_id_command(void);
drv_vofa_status_t yaw_experiment_uart_send_raw(const uint8_t *,uint16_t);
#endif
#endif
