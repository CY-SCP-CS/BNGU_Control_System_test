#include "App/Armored/gimbal/app_Armored_gimbal.h"

#include "drv_imu.h"
#include "Bsp/bsp_can.h"
#include "Drv/Drv_dbus/drv_dbus.h"
#include "Drv/Drv_motor/drv_motor.h"
#include "Lib/Lib_math/lib_math.h"
#include "Lib/Lib_pid/lib_pid.h"

#include <math.h>

#define HERO_YAW_QUERY_CAN_ID       0x141U
#define GIMBAL_CTRL_PERIOD_TICKS    4U
#define GIMBAL_CTRL_DT              (GIMBAL_CTRL_PERIOD_TICKS * 0.001f)
#define PITCH_SOFT_TARGET_RATE_CPS  3500
#define PITCH_SOFT_ZONE_COUNT       128.0f
#define PITCH_CURRENT_CAN_ID        0x1FEU
#define PITCH_CURRENT_SLOT          (HERO_PITCH_FEEDBACK_ID - 0x205U)
#if HERO_PITCH_FEEDBACK_ID < 0x205U || HERO_PITCH_FEEDBACK_ID > 0x208U
#error "Pitch feedback ID outside the 0x1FE current group"
#endif

#define PITCH_SOFT_MIN_COUNT        ((float)HERO_PITCH_TOP_COUNT)
#define PITCH_SOFT_MAX_COUNT        ((float)HERO_PITCH_BOTTOM_COUNT)
#define YAW_MIN_COUNT               25400
#define YAW_ZERO_COUNT              33540
#define YAW_MAX_COUNT               40000
#define YAW_HOME_PERIOD_MS          4U
#define YAW_HOME_FEEDBACK_TIMEOUT_MS 20U
#define YAW_HOME_TIMEOUT_MS         15000U
#define YAW_HOME_TOLERANCE_DEG      1.0f
#define YAW_HOME_SETTLED_FRAMES     3U
#define YAW_HOME_CURRENT_LIMIT      204
float a = 0.7;

typedef struct {
    lib_pid_t position_loop;
    lib_pid_t speed_loop;
} armored_gimbal_axis_pid_t;

typedef struct {
    uint32_t query_submitted;
    uint32_t query_failed;
    uint32_t current_submitted;
    uint32_t current_failed;
    uint32_t frames_received;
    uint32_t feedback_decoded;
    uint8_t last_frame_length;
    uint8_t last_frame_command;
} armored_gimbal_yaw_feedback_debug_t;

armored_gimbal_axis_pid_t s_yaw_pid;
armored_gimbal_axis_pid_t s_pitch_pid;
drv_motor_data_t s_yaw_feedback;
volatile armored_gimbal_yaw_feedback_debug_t s_yaw_feedback_debug;
drv_motor_data_t s_pitch_feedback;
/* Keil Watch：反馈帧计数、相对实测中心的偏差和模拟目标。 */
static volatile uint32_t s_pitch_feedback_frames;
static volatile int32_t s_pitch_offset_count;
static uint8_t s_pitch_target_initialized;
static float s_pitch_target_count;
static float s_pitch_current_output;
//yaw
static drv_imu_t *app_gimbal_imu;
static uint32_t s_gimbal_last_imu_tick;
static volatile bool s_yaw_feedback_updated;
float target_Y = 0;  /* 单位 0.01° */
static bool s_yaw_target_initialized;
static const float yaw_cdeg_per_count = 36000.0f / 65536.0f;

static float normalize(int16_t ch)
{
    return (float)(ch - DRV_DBUS_CHANNEL_CENTER) / (float)DRV_DBUS_CHANNEL_RANGE;
}
static void armored_gimbal_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    switch (std_id) {
    case HERO_YAW_FEEDBACK_ID:
        s_yaw_feedback_debug.frames_received++;
        s_yaw_feedback_debug.last_frame_length = len;
        s_yaw_feedback_debug.last_frame_command = len > 0U ? data[0] : 0U;
        if (len == 8U && data[0] == 0x9CU) {
            drv_motor_solve_lk(data, &s_yaw_feedback);
            s_yaw_feedback_debug.feedback_decoded++;
        }
        break;
    case HERO_PITCH_FEEDBACK_ID:
        if (len != 8U || data[0] >= 0x20U) break;
        drv_motor_solve_dji(data, &s_pitch_feedback);
        s_pitch_offset_count = (int32_t)s_pitch_feedback.angle - (int32_t)HERO_PITCH_CENTER_COUNT;
        ++s_pitch_feedback_frames;
        break;
    default:
        break;
    }
}

static void armored_gimbal_axis_pid_init(void)
{
    //yaw
    lib_pid_init(&s_yaw_pid.position_loop, 1, 0, 0,
                 0.0f, 0.0f, 0.0f, 0.0f, -1100.0f, 1100.0f, 110);
    lib_pid_init(&s_yaw_pid.speed_loop, 1, 0, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f,
                 -2048, 2048, 216.0f);
    //pitch
    lib_pid_init(&s_pitch_pid.position_loop, 1, 0.03, 0,
                 0.0f, 0.0f, 0.0f, 0.0f, -320.0f, 320.0f, 32);
    lib_pid_init(&s_pitch_pid.speed_loop, 20, 0, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f,
                 -16000, 16000, 1600);
}


static void app_pitch_soft_limit_calculation(uint16_t channel, float actual_count, float actual_rad_s)
{
    if (!s_pitch_target_initialized) {
        s_pitch_target_count = actual_count;
        s_pitch_target_initialized = 1U;
    }
    const float centered = (float)channel - DRV_DBUS_CHANNEL_CENTER;
    const float stick = fabsf(centered) <= 5.0f ? 0.0f : lib_clamp(centered / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);

    s_pitch_target_count = lib_clamp(
        s_pitch_target_count - stick * PITCH_SOFT_TARGET_RATE_CPS * GIMBAL_CTRL_DT,
        PITCH_SOFT_MIN_COUNT, PITCH_SOFT_MAX_COUNT);

    const float positive_limit_rad_s = s_pitch_pid.position_loop.max_out * lib_clamp(
        (PITCH_SOFT_MAX_COUNT - actual_count) / PITCH_SOFT_ZONE_COUNT,0.0f, 1.0f);
    const float negative_limit_rad_s = s_pitch_pid.position_loop.min_out * lib_clamp(
        (actual_count - PITCH_SOFT_MIN_COUNT) / PITCH_SOFT_ZONE_COUNT,0.0f, 1.0f);

    /* 到位时仅将位置环误差置零，保留摇杆累积目标和速度环制动。 */
    const bool at_target = fabsf(s_pitch_target_count - actual_count) <= HERO_PITCH_POSITION_DEADBAND_COUNT;
    const float position_target = at_target ? actual_count : s_pitch_target_count;
    const float position_rad_s = lib_pid_calc(&s_pitch_pid.position_loop, position_target, actual_count, GIMBAL_CTRL_DT);
    const float target_rad_s = lib_clamp(position_rad_s, negative_limit_rad_s, positive_limit_rad_s);

    s_pitch_current_output = lib_pid_calc(&s_pitch_pid.speed_loop, target_rad_s, actual_rad_s, GIMBAL_CTRL_DT);
}

static void app_gimbal_pitch_send(int16_t current)
{
    uint8_t frame[8] = {0};
    drv_motor_set_dji(frame, PITCH_CURRENT_SLOT, current);
    bsp_can_tx(&hcan2, PITCH_CURRENT_CAN_ID, frame);
}

static void app_gimbal_pitch_ctrl(const drv_dbus_data_t *dbus)
{
    if (dbus == NULL) {
        app_gimbal_pitch_send(0);
        return;
    }
    app_pitch_soft_limit_calculation(dbus->rc.ch[3], (float)s_pitch_feedback.angle,
                                     lib_rpm_to_rad_s((float)s_pitch_feedback.speed));
    const float current = lib_clamp(s_pitch_current_output,
        DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);
    app_gimbal_pitch_send((int16_t)current);
}

static void app_yaw_calculation(uint16_t channel, float actual_cdeg)
{
    if (!s_yaw_target_initialized) {
        target_Y = actual_cdeg;
        s_yaw_target_initialized = true;
    }
    /* 摇杆反向，死区为 5 个通道计数。a 为满杆每周期增量（度）。 */
    if (fabsf((float)channel - DRV_DBUS_CHANNEL_CENTER) > 5.0f) {
        target_Y -= normalize((int16_t)channel) * a * 100.0f;
    }
    target_Y = lib_clamp(target_Y, YAW_MIN_COUNT * yaw_cdeg_per_count,
                         YAW_MAX_COUNT * yaw_cdeg_per_count);
}

static void app_gimbal_yaw_ctrl(const drv_dbus_data_t *dbus)
{
    uint8_t frame[8];
    if (dbus == NULL || s_yaw_feedback_debug.feedback_decoded == 0U) {
        s_yaw_target_initialized = false;
        drv_motor_set_lk(frame, 0);
        bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
        return;
    }
    const float actual_cdeg = (float)s_yaw_feedback.angle * yaw_cdeg_per_count;
    app_yaw_calculation(dbus->rc.ch[0], actual_cdeg);

    const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop,
        target_Y, actual_cdeg, GIMBAL_CTRL_DT);
    const float output = lib_pid_calc(&s_yaw_pid.speed_loop,
        target_speed, (float)s_yaw_feedback.speed, GIMBAL_CTRL_DT);

    drv_motor_set_lk(frame, (int16_t)output);
    bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
}

void app_armored_gimbal_yaw_home(void)
{
    armored_gimbal_axis_pid_init();
    bsp_can_rx_reg(&hcan2, HERO_YAW_FEEDBACK_ID, armored_gimbal_feedback);

    uint8_t frame[8];
    const float cdeg_per_count = 36000.0f / 65535.0f;
    const float target_cdeg = YAW_ZERO_COUNT * cdeg_per_count;
    /* 冷启动先等电机就绪，收到首帧后再使用运行中的反馈超时。 */
    const uint32_t first_feedback_timeout_ms = 2000U;
    const uint32_t start = HAL_GetTick();
    uint32_t last_feedback = start;
    uint32_t feedback_timeout_ms = first_feedback_timeout_ms;
    uint32_t sequence = s_yaw_feedback_debug.feedback_decoded;
    uint8_t settled_frames = 0U;

    while (settled_frames < YAW_HOME_SETTLED_FRAMES &&
           HAL_GetTick() - start < YAW_HOME_TIMEOUT_MS &&
           HAL_GetTick() - last_feedback < feedback_timeout_ms) {
        const uint32_t cycle_start = HAL_GetTick();
        /* 与正常 Yaw 同步：周期中点查询，周期末读取中断反馈并发送电流。 */
        while (HAL_GetTick() - cycle_start < YAW_HOME_PERIOD_MS / 2U) {}
        drv_motor_get_lk(frame);
        bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
        while (HAL_GetTick() - cycle_start < YAW_HOME_PERIOD_MS) {}

        /* 序号与电机数据取自同一帧，跨周期到达的反馈也只处理一次。 */
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        const uint32_t received = s_yaw_feedback_debug.feedback_decoded;
        const drv_motor_data_t feedback = s_yaw_feedback;
        __set_PRIMASK(irq_state);
        if (sequence == received) {
            settled_frames = 0U;
            drv_motor_set_lk(frame, 0);
            bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
            continue;
        }
        sequence = received;
        last_feedback = HAL_GetTick();
        feedback_timeout_ms = YAW_HOME_FEEDBACK_TIMEOUT_MS;
        const float actual_cdeg = (float)feedback.angle * cdeg_per_count;
        const bool settled = fabsf(target_cdeg - actual_cdeg) <= YAW_HOME_TOLERANCE_DEG * 100.0f &&
                             feedback.speed == 0;
        settled_frames = settled ? settled_frames + 1U : 0U;

        const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop,
            target_cdeg, actual_cdeg, GIMBAL_CTRL_DT);
        const float output = lib_pid_calc(&s_yaw_pid.speed_loop,
            target_speed, (float)feedback.speed, GIMBAL_CTRL_DT);

        const float current = lib_clamp(output, -YAW_HOME_CURRENT_LIMIT, YAW_HOME_CURRENT_LIMIT);
        const bool outward = (feedback.angle <= YAW_MIN_COUNT && current < 0) ||
                             (feedback.angle >= YAW_MAX_COUNT && current > 0);
        drv_motor_set_lk(frame, settled || outward ? 0 : (int16_t)current);
        bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
    }
    drv_motor_set_lk(frame, 0);
    bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
}

static void armored_gimbal_update_imu(void)
{
    const bool has_sample = drv_imu_port_snapshot_update(app_gimbal_imu) != 0U;
    (void)drv_imu_port_async_start();
    if (has_sample) {
        const uint32_t now = HAL_GetTick();
        const float dt_s = (float)(now - s_gimbal_last_imu_tick) * 0.001f;
        s_gimbal_last_imu_tick = now;
        if (dt_s > 0.0f && dt_s <= 0.1f) {
            drv_imu_data_convert(app_gimbal_imu);
            drv_imu_update(app_gimbal_imu, dt_s);
            drv_imu_quat_to_euler(app_gimbal_imu);
        }
    }
}

void app_armored_gimbal_init(drv_imu_t *imu_data)
{
    app_gimbal_imu = imu_data;
    s_gimbal_last_imu_tick = HAL_GetTick();
    armored_gimbal_axis_pid_init();
    //pitch
    s_yaw_target_initialized = false;
    s_pitch_feedback_frames = 0U;
    s_pitch_target_initialized = 0U;
    s_pitch_current_output = 0.0f;
    bsp_can_rx_reg(&hcan2, HERO_YAW_FEEDBACK_ID, armored_gimbal_feedback);
    bsp_can_rx_reg(&hcan2, HERO_PITCH_FEEDBACK_ID, armored_gimbal_feedback);
    app_gimbal_pitch_send(0);
}
static void armored_gimbal_yaw_poll_feedback(void)
{
    uint8_t frame[8];
    drv_motor_get_lk(frame);
    if (bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame) == 0U) {
        s_yaw_feedback_debug.query_submitted++;
    } else {
        s_yaw_feedback_debug.query_failed++;
    }
}

void app_armored_gimbal_ctrl_1khz(void)
{
    static uint8_t ticks;
    armored_gimbal_update_imu();
    // 周期中点查询，周期末发送电流，给 CAN 接收中断留出处理时间。
    ++ticks;
    if (ticks == GIMBAL_CTRL_PERIOD_TICKS / 2U) {
        armored_gimbal_yaw_poll_feedback();
    }
    if (ticks < GIMBAL_CTRL_PERIOD_TICKS) {
        return;
    }
    ticks = 0U;
    const drv_dbus_data_t *dbus = drv_dbus_port_get_data();
    app_gimbal_yaw_ctrl(dbus);
    app_gimbal_pitch_ctrl(dbus);
}

