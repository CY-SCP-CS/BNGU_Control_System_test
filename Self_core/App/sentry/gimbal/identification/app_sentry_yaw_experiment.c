#include "app_sentry_yaw_experiment.h"
#if SENTRY_YAW_ID_ENABLE
#include "app_sentry_yaw_uart.h"
#include "app_sentry_yaw_raw.h"
#include "bsp_tim.h"
#include "lib_math.h"
#include <math.h>
#include <string.h>
app_sentry_yaw_id_t app_sentry_yaw_experiment_state;
static app_sentry_yaw_raw_t s_yaw_raw;
#if SENTRY_YAW_ID_WINDOW_LOG_ENABLE
#include "app_sentry_yaw_window.h"
static yaw_window_t s_yaw_window;
#endif
#if SENTRY_YAW_FRICTION_ENABLE
#include "app_sentry_yaw_friction.h"
volatile uint8_t sentry_yaw_friction_request;
static yaw_friction_t s_yaw_friction;
#endif
void app_sentry_yaw_experiment_init(void)
{
    memset(&app_sentry_yaw_experiment_state,0,sizeof(app_sentry_yaw_experiment_state));
    memset(&s_yaw_raw,0,sizeof(s_yaw_raw));
#if SENTRY_YAW_ID_WINDOW_LOG_ENABLE
    memset(&s_yaw_window,0,sizeof(s_yaw_window));
#endif
#if SENTRY_YAW_FRICTION_ENABLE
    memset(&s_yaw_friction,0,sizeof(s_yaw_friction));
    sentry_yaw_friction_request=0;
#endif
}
#endif
#if SENTRY_YAW_ID_ENABLE
void app_sentry_yaw_experiment_prepare(const yaw_experiment_context_t *ctx,const app_gimbal_dbus_input_t *input,uint8_t feedback_ok)
{
    uint32_t now_us = bsp_tim_get_tick_us();
    float small_angle = SENTRY_GIMBAL_S_YAW_DIR * lib_enc13_relative_rad(
        (*ctx->motor).feedback[MOTOR_YAW_S].angle, SENTRY_GIMBAL_S_YAW_ZERO);
    float small_rate = SENTRY_GIMBAL_S_YAW_DIR * lib_rpm_to_rad_s(
        (float)(*ctx->motor).feedback[MOTOR_YAW_S].speed);
    uint8_t ready = feedback_ok && (*ctx->startup).is_ready && (*ctx->sampling).instance
        && (*ctx->sampling).is_valid && input->source != APP_GIMBAL_INPUT_ESTOP;
#if SENTRY_YAW_FRICTION_ENABLE
    uint8_t request=sentry_yaw_friction_request;sentry_yaw_friction_request=0;
    float large_angle=SENTRY_GIMBAL_L_YAW_DIR*lib_enc13_relative_rad(
        (*ctx->motor).feedback[MOTOR_YAW_L].angle,SENTRY_GIMBAL_L_YAW_ZERO);
    yaw_friction_tick(&s_yaw_friction,&app_sentry_yaw_experiment_state,request,now_us,ready,
        (*ctx->pose).euler.yaw,(*ctx->pose).euler.pitch,large_angle,small_angle,(*ctx->pose).yaw_rate,small_rate);
    return;
#endif
#if SENTRY_YAW_ID_PASSIVE_ENABLE
    app_sentry_yaw_id_tick(&app_sentry_yaw_experiment_state,now_us,ready,
        (*ctx->pose).euler.yaw,small_angle,(*ctx->pose).yaw_rate,small_rate);
    return; /* IDLE: no holding, no injection, ordinary RC targets remain active. */
#endif
#if SENTRY_YAW_ID_AUTO_ENABLE
    if (yaw_experiment_uart_take_id_command() == 'X')
        app_sentry_yaw_id_abort(&app_sentry_yaw_experiment_state, YAW_ID_IO);
    app_sentry_yaw_id_auto(&app_sentry_yaw_experiment_state, now_us, ready,
        (*ctx->pose).euler.yaw, (*ctx->pose).euler.pitch, small_angle);
#else
    app_sentry_yaw_id_command(&app_sentry_yaw_experiment_state, yaw_experiment_uart_take_id_command(), now_us,
        ready, (*ctx->pose).euler.yaw, (*ctx->pose).euler.pitch, small_angle);
#endif
    app_sentry_yaw_id_tick(&app_sentry_yaw_experiment_state, now_us, ready, (*ctx->pose).euler.yaw,
        small_angle, (*ctx->pose).yaw_rate, small_rate);
}

void app_sentry_yaw_experiment_send(const yaw_experiment_context_t *ctx,uint8_t can_rejected)
{
#if SENTRY_UART1_TX_TEST_ENABLE
    (void)can_rejected;
    return;
#endif
    float data[YAW_EXPERIMENT_CHANNEL_COUNT] = {0};
    float small_angle = SENTRY_GIMBAL_S_YAW_DIR * lib_enc13_relative_rad(
        (*ctx->motor).feedback[MOTOR_YAW_S].angle, SENTRY_GIMBAL_S_YAW_ZERO);
    float small_rate = SENTRY_GIMBAL_S_YAW_DIR * lib_rpm_to_rad_s(
        (float)(*ctx->motor).feedback[MOTOR_YAW_S].speed);
    drv_imu_real_t gyro = {0};
    if ((*ctx->sampling).instance) drv_imu_get_body_gyro((*ctx->sampling).instance, &gyro);
    data[0] = (float)app_sentry_yaw_experiment_state.sequence;
    data[1] = (float)app_sentry_yaw_experiment_state.elapsed_us * 1e-6f;
    data[2] = (float)app_sentry_yaw_experiment_state.phase;
    data[3] = (float)(app_sentry_yaw_experiment_state.flags | (can_rejected ? YAW_ID_CAN_REJECT : 0U));
    data[4] = app_sentry_yaw_experiment_state.unwrapped_yaw;
    data[5] = small_angle;
    data[6] = (*ctx->pose).yaw_rate-small_rate;
    data[7] = small_rate;
    data[8] = gyro.z;
    data[9] = (*ctx->pose).yaw_rate;
    data[10] = SENTRY_GIMBAL_L_YAW_DIR*(float)(*ctx->motor).current[MOTOR_YAW_L];
    data[11] = SENTRY_GIMBAL_S_YAW_DIR*(float)(*ctx->motor).current[MOTOR_YAW_S];
    data[12] = SENTRY_GIMBAL_L_YAW_DIR*(float)(*ctx->motor).feedback[MOTOR_YAW_L].current;
    data[13] = SENTRY_GIMBAL_S_YAW_DIR*(float)(*ctx->motor).feedback[MOTOR_YAW_S].current;
    data[14] = app_sentry_yaw_experiment_state.excitation[0];
    data[15] = app_sentry_yaw_experiment_state.excitation[1];
    data[16] = app_sentry_yaw_experiment_state.baseline[0];
    data[17] = app_sentry_yaw_experiment_state.baseline[1];
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint32_t age_l = bsp_tim_get_tick_ms()-(*ctx->motor).rx_tick_ms[MOTOR_YAW_L];
    uint32_t age_s = bsp_tim_get_tick_ms()-(*ctx->motor).rx_tick_ms[MOTOR_YAW_S];
    __set_PRIMASK(irq);
    data[18] = (float)age_l;
    data[19] = (float)age_s;
    data[20] = (float)(bsp_tim_get_tick_ms()-(*ctx->sampling).ahrs_tick_ms);
    data[21] = (*ctx->command).yaw_tar_angle;
    data[22] = (float)app_sentry_yaw_experiment_state.tx_drops;
    data[23] = app_sentry_yaw_experiment_state.dt_us;
    drv_vofa_status_t tx;
#if SENTRY_YAW_ID_RAW
    float values[4]={data[10],data[11],data[14],data[15]};
    uint8_t flags=(uint8_t)data[3];
    if (can_rejected) values[0]=s_yaw_raw.previous[0], values[1]=s_yaw_raw.previous[1];
    float age=fmaxf(data[18],fmaxf(data[19],data[20]));
#if SENTRY_YAW_ID_WINDOW_LOG_ENABLE
    float window_q[2]={SENTRY_GIMBAL_L_YAW_DIR*lib_enc13_relative_rad(
        (*ctx->motor).feedback[MOTOR_YAW_L].angle,SENTRY_GIMBAL_L_YAW_ZERO),small_angle};
    float window_v[2]={gyro.z-small_rate,small_rate};
    yaw_window_update(&s_yaw_window,app_sentry_yaw_experiment_state.last_us,
        (uint8_t)(app_sentry_yaw_experiment_state.phase|(app_sentry_yaw_experiment_state.auto_step<<3)),
        flags,(uint8_t)fminf(age,255),window_q,window_v,values);
#endif
#if SENTRY_YAW_ID_AUTO_ENABLE && SENTRY_YAW_ID_ENCODER_LOG_ENABLE
    uint8_t packet[SENTRY_YAW_ID_WINDOW_LOG_ENABLE ? YAW_WINDOW_SIZE : ((SENTRY_YAW_FRICTION_ENABLE || SENTRY_YAW_ID_EXTENDED_LOG_ENABLE) ? 48 : YAW_RAW_ENCODER_SIZE)];
#else
    uint8_t packet[YAW_RAW_SIZE];
#endif
    if (!yaw_raw_update(&s_yaw_raw,packet,app_sentry_yaw_experiment_state.last_us,app_sentry_yaw_experiment_state.phase,flags,
        (uint8_t)fminf(age,255), (uint16_t)fminf(fmaxf(data[23],0),65535),data[6],data[7],values)) return;
#if SENTRY_YAW_ID_AUTO_ENABLE
    /* v3 keeps the same 28-byte layout; phase and automatic step share byte3. */
    packet[2]=3U;
    packet[3]=(uint8_t)(app_sentry_yaw_experiment_state.phase | (app_sentry_yaw_experiment_state.auto_step<<3));
#if SENTRY_YAW_ID_ENCODER_LOG_ENABLE
    float large_angle=SENTRY_GIMBAL_L_YAW_DIR * lib_enc13_relative_rad(
        (*ctx->motor).feedback[MOTOR_YAW_L].angle,SENTRY_GIMBAL_L_YAW_ZERO);
    yaw_raw_append_encoders(packet,large_angle,small_angle);
#if SENTRY_YAW_FRICTION_ENABLE || SENTRY_YAW_ID_EXTENDED_LOG_ENABLE
    packet[2]=SENTRY_YAW_FRICTION_ENABLE ? 5U : 6U;
    yaw_raw_u16(packet+30,(uint16_t)yaw_raw_quantize(gyro.z*1000,packet+22));
    yaw_raw_u16(packet+32,(uint16_t)yaw_raw_quantize((*ctx->pose).yaw_rate*1000,packet+22));
    yaw_raw_u16(packet+34,(uint16_t)(int16_t)data[12]);
    yaw_raw_u16(packet+36,(uint16_t)(int16_t)data[13]);
    packet[38]=(uint8_t)fminf(data[18],255);packet[39]=(uint8_t)fminf(data[19],255);
    packet[40]=(uint8_t)fminf(data[20],255);
#if SENTRY_YAW_FRICTION_ENABLE
    packet[41]=(uint8_t)(s_yaw_friction.part | (s_yaw_friction.fault<<4));
    yaw_raw_u16(packet+42,(uint16_t)yaw_raw_quantize(s_yaw_friction.command,packet+22));
#else
    packet[41]=0U; /* Reserved; v6 is a dynamic campaign, not a friction sweep. */
    yaw_raw_u16(packet+42,0U);
#endif
    yaw_raw_u16(packet+44,(uint16_t)yaw_raw_quantize((*ctx->pose).euler.pitch*1000,packet+22));
    yaw_raw_u16(packet+46,yaw_raw_crc(packet,46));
#endif
#else
    yaw_raw_u16(packet+26,yaw_raw_crc(packet,26));
#endif
#endif
    uint16_t packet_size=sizeof(packet);
#if SENTRY_YAW_ID_WINDOW_LOG_ENABLE
    packet_size=48U;
    if (s_yaw_window.ready) {
        yaw_window_pack(&s_yaw_window,packet,window_q,window_v,values,flags,(uint8_t)fminf(age,255));
        packet_size=YAW_WINDOW_SIZE;
    }
#endif
    tx=yaw_experiment_uart_send_raw(packet,packet_size);
#else
    tx=yaw_experiment_uart_send(data);
#endif
    if (tx != DRV_VOFA_OK) {
        if (++app_sentry_yaw_experiment_state.tx_drops >= 10U) app_sentry_yaw_id_abort(&app_sentry_yaw_experiment_state, YAW_ID_IO);
    }
}
#endif
