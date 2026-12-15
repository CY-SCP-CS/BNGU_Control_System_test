/**
 * @file    drv_imu.c
 * @brief   BMI088 六轴 IMU 驱动实现 (纯逻辑层)
 */
#include "drv_imu.h"
#include "drv_imu_filter_internal.h"
#include <math.h>
#include <string.h>

// ─── 常量 ─────────────────────────────────────────

#define DRV_IMU_RAD_TO_DEG              57.29578f
#define DRV_IMU_DEG_TO_RAD              0.01745329f
#define DRV_IMU_GYRO_2000_LSB_TO_RADPS  (2000.0f / 32768.0f * DRV_IMU_DEG_TO_RAD)
#define DRV_IMU_ACC_6G_LSB_TO_G         (6.0f / 32768.0f)

#define DRV_IMU_MAHONY_KP               0.2f
#define DRV_IMU_MAHONY_KI               0.05f

#define BMI088_ACC_CONF_NORMAL_1600_HZ   0xACU
#define BMI088_GYRO_BW_116_ODR_1000_HZ  0x02U

#define BMI088_ACC_CS_HIGH(imu, ctx) \
    do { if ((imu)->bus.acc_cs) (imu)->bus.acc_cs(ctx, 1); } while (0)
#define BMI088_ACC_CS_LOW(imu, ctx)  \
    do { if ((imu)->bus.acc_cs) (imu)->bus.acc_cs(ctx, 0); } while (0)
#define BMI088_GYRO_CS_HIGH(imu, ctx) \
    do { if ((imu)->bus.gyro_cs) (imu)->bus.gyro_cs(ctx, 1); } while (0)
#define BMI088_GYRO_CS_LOW(imu, ctx)  \
    do { if ((imu)->bus.gyro_cs) (imu)->bus.gyro_cs(ctx, 0); } while (0)

// ─── 私有函数: SPI 读写 ───────────────────────────

static uint8_t acc_read_reg(drv_imu_t *imu, uint8_t reg)
{
    uint8_t tx[3] = {reg | 0x80, 0, 0};
    uint8_t rx[3] = {0};

    BMI088_ACC_CS_LOW(imu, imu->bus.acc_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx, rx, 3);
    BMI088_ACC_CS_HIGH(imu, imu->bus.acc_cs_ctx);

    return rx[2];   /* ACC 需要先发地址, 再收 2 字节, 第 2 字节为有效数据 */
}

static void acc_write_reg(drv_imu_t *imu, uint8_t reg, uint8_t data)
{
    uint8_t tx[2] = {reg & 0x7F, data};
    uint8_t rx[2] = {0};

    BMI088_ACC_CS_LOW(imu, imu->bus.acc_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx, rx, 2);
    BMI088_ACC_CS_HIGH(imu, imu->bus.acc_cs_ctx);
}

static void gyro_write_reg(drv_imu_t *imu, uint8_t reg, uint8_t data)
{
    uint8_t tx[2] = {reg & 0x7F, data};
    uint8_t rx[2] = {0};

    BMI088_GYRO_CS_LOW(imu, imu->bus.gyro_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx, rx, 2);
    BMI088_GYRO_CS_HIGH(imu, imu->bus.gyro_cs_ctx);
}

// ─── 私有函数: 延时 ───────────────────────────────

static void imu_delay(drv_imu_t *imu, uint32_t ms)
{
    if (imu->bus.delay_ms)
        imu->bus.delay_ms(ms);
}

// ─── 私有函数: 欧拉角转换 (三种模式) ─────────────

/**
 * @brief  XYZ 模式 — 锁 pitch (默认, 原始代码行为)
 * @note   singularity: |2*(q0*q1 + q2*q3)| >= 0.9995 → roll = ±90°
 *         lock: pitch = 0
 */
static void euler_xyz(const drv_imu_quat_t *q, drv_imu_euler_t *euler)
{
    float q0 = q->q0, q1 = q->q1;
    float q2 = q->q2, q3 = q->q3;

    float sinr = 2.0f * (q0 * q1 + q2 * q3);

    if (fabsf(sinr) < 0.9995f) {
        euler->roll  = asinf(sinr) * DRV_IMU_RAD_TO_DEG;
        euler->pitch = atan2f(2.0f * (q0 * q2 - q1 * q3),
                                  1.0f - 2.0f * (q1 * q1 + q2 * q2)) * DRV_IMU_RAD_TO_DEG;
        euler->yaw   = atan2f(2.0f * (q0 * q3 - q1 * q2),
                                  1.0f - 2.0f * (q1 * q1 + q3 * q3)) * DRV_IMU_RAD_TO_DEG;
    } else {
        euler->roll  = copysignf(90.0f, sinr);
        euler->pitch = 0.0f;    /* ← LOCKED */
        euler->yaw   = atan2f(2.0f * (q1 * q2 + q0 * q3),
                                  q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3) * DRV_IMU_RAD_TO_DEG;
    }
}

/**
 * @brief  ZYX 模式 — 锁 roll
 * @note   singularity: cos(pitch) ≈ 0 → pitch = ±90°
 *         lock: roll = 0
 *         formulas based on ZYX intrinsic (R = Rx * Ry * Rz):
 *           yaw   = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2² + q3²))
 *           pitch = -asin(2*(q1*q3 - q0*q2))
 *           roll  = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1² + q2²))
 */
static void euler_zyx(const drv_imu_quat_t *q, drv_imu_euler_t *euler)
{
    float q0 = q->q0, q1 = q->q1;
    float q2 = q->q2, q3 = q->q3;

    float sinp = 2.0f * (q1 * q3 - q0 * q2);

    if (fabsf(sinp) < 0.9995f) {
        euler->yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2),
                                  1.0f - 2.0f * (q2 * q2 + q3 * q3)) * DRV_IMU_RAD_TO_DEG;
        euler->pitch = -asinf(sinp) * DRV_IMU_RAD_TO_DEG;
        euler->roll  = atan2f(2.0f * (q0 * q1 + q2 * q3),
                                  1.0f - 2.0f * (q1 * q1 + q2 * q2)) * DRV_IMU_RAD_TO_DEG;
    } else {
        euler->pitch = copysignf(90.0f, -sinp);
        euler->roll  = 0.0f;    /* ← LOCKED */
        euler->yaw   = atan2f(2.0f * (q1 * q2 - q0 * q3),
                                  2.0f * (q0 * q1 + q2 * q3)) * DRV_IMU_RAD_TO_DEG;
    }
}

/**
 * @brief  YXZ 模式 — 锁 yaw
 * @note   singularity: |2*(q0*q1 + q2*q3)| >= 0.9995 → roll = ±90°
 *         lock: yaw = 0
 *         在 roll=±90°, yaw=0 时, pitch 由 asin(2*(q1*q3 - q0*q2)) 计算
 */
static void euler_yxz(const drv_imu_quat_t *q, drv_imu_euler_t *euler)
{
    float q0 = q->q0, q1 = q->q1;
    float q2 = q->q2, q3 = q->q3;

    float sinr = 2.0f * (q0 * q1 + q2 * q3);

    if (fabsf(sinr) < 0.9995f) {
        /* 正常情况同 XYZ */
        euler->roll  = asinf(sinr) * DRV_IMU_RAD_TO_DEG;
        euler->pitch = atan2f(2.0f * (q0 * q2 - q1 * q3),
                                  1.0f - 2.0f * (q1 * q1 + q2 * q2)) * DRV_IMU_RAD_TO_DEG;
        euler->yaw   = atan2f(2.0f * (q0 * q3 - q1 * q2),
                                  1.0f - 2.0f * (q1 * q1 + q3 * q3)) * DRV_IMU_RAD_TO_DEG;
    } else {
        euler->roll = copysignf(90.0f, sinr);
        euler->yaw  = 0.0f;     /* ← LOCKED */
        /* 在 roll=±90°, yaw=0 时计算 pitch:
         * R = Rz(0) * Ry(pitch) * Rx(±90°) = Ry(pitch) * Rx(±90°)
         * R[2][0] = 2*(q1*q3 - q0*q2) = sin(pitch)
         * R[1][0] = 2*(q0*q3 + q1*q2) = 0 (yaw=0 时恒为 0)
         * → pitch = asin(2*(q1*q3 - q0*q2))
         */
        float sp = 2.0f * (q1 * q3 - q0 * q2);
        if (sp > 1.0f) sp = 1.0f;
        if (sp < -1.0f) sp = -1.0f;
        euler->pitch = asinf(sp) * DRV_IMU_RAD_TO_DEG;
    }
}

// ─── 接口实现 ─────────────────────────────────────

void drv_imu_init(drv_imu_t *imu, const drv_imu_bus_t *bus)
{
    if (!imu) return;
    memset(imu, 0, sizeof(*imu));

    if (bus) imu->bus = *bus;

    imu->euler_mode    = DRV_IMU_EULER_XYZ;
    imu->acc_lsb_to_g  = DRV_IMU_ACC_6G_LSB_TO_G;
    imu->gyro_lsb_to_radps = DRV_IMU_GYRO_2000_LSB_TO_RADPS;
    imu->quat.q0       = 1.0f;
    imu->mounting_quat.q0 = 1.0f;
    drv_imu_mag_default_config(&imu->mag_config);
    imu->mag.status = DRV_IMU_MAG_UNCALIBRATED;
    drv_imu_ekf_default_config(&imu->ekf_config);
    drv_imu_vqf_default_config(&imu->vqf_config);
    drv_imu_reset_filter(imu);
}

uint8_t drv_imu_set_algorithm(drv_imu_t *imu, drv_imu_algorithm_t algorithm)
{
    if (!imu || (algorithm != DRV_IMU_ALGO_MAHONY && algorithm != DRV_IMU_ALGO_EKF
                 && algorithm != DRV_IMU_ALGO_VQF)) {
        return 0U;
    }
    if (imu->algorithm != algorithm) {
        imu->algorithm = algorithm;
        drv_imu_reset_filter(imu);
    }
    return 1U;
}

void drv_imu_reset_filter(drv_imu_t *imu)
{
    if (!imu) return;
    imu_filter_quat_normalize(&imu->quat);
    memset(imu->integral_fb, 0, sizeof(imu->integral_fb));
    memset(&imu->filter, 0, sizeof(imu->filter));
    switch (imu->algorithm) {
        case DRV_IMU_ALGO_EKF:
            drv_imu_ekf_reset(imu);
            break;
        case DRV_IMU_ALGO_VQF:
            drv_imu_vqf_reset(imu);
            break;
        default:
            imu->algorithm = DRV_IMU_ALGO_MAHONY;
            break;
    }
}

uint8_t drv_imu_filter_is_ready(const drv_imu_t *imu)
{
    if (!imu) return 0U;
    if (imu->algorithm == DRV_IMU_ALGO_VQF) {
        const drv_imu_vqf_state_t *s = &imu->filter.vqf;
        const drv_imu_vqf_config_t *c = &imu->vqf_config;
        if (!s->lp_initialized[VQF_LP_ACC]) return 0U;
        if (c->rest_bias_enabled
            && (!s->lp_initialized[VQF_LP_REST_GYR]
                || !s->lp_initialized[VQF_LP_REST_ACC])) return 0U;
        if ((c->motion_bias_enabled || c->rest_bias_enabled)
            && (!s->lp_initialized[VQF_LP_MOTION_R]
                || !s->lp_initialized[VQF_LP_MOTION_BIAS])) return 0U;
        return 1U;
    }
    return imu->algorithm == DRV_IMU_ALGO_MAHONY || imu->algorithm == DRV_IMU_ALGO_EKF;
}

void drv_imu_update(drv_imu_t *imu, float dt)
{
    if (!imu) return;
    switch (imu->algorithm) {
        case DRV_IMU_ALGO_MAHONY:
            drv_imu_mahony_update(imu, dt);
            break;
        case DRV_IMU_ALGO_EKF:
            drv_imu_ekf_update(imu, dt);
            break;
        case DRV_IMU_ALGO_VQF:
            drv_imu_vqf_update(imu, dt);
            break;
        default:
            break;
    }
}

void drv_imu_set_euler_mode(drv_imu_t *imu, drv_imu_euler_mode_t mode)
{
    if (mode > DRV_IMU_EULER_YXZ) return;
    imu->euler_mode = mode;
}

uint8_t drv_imu_set_mounting(drv_imu_t *imu, float roll_deg, float pitch_deg, float yaw_deg)
{
    if (!imu || !isfinite(roll_deg) || !isfinite(pitch_deg) || !isfinite(yaw_deg)) {
        return 0U;
    }
    /* 固定安装旋转用 ZYX 定义，与最终选择的欧拉角显示模式无关。 */
    float r = 0.5f * roll_deg * IMU_FILTER_DEG_TO_RAD;
    float p = 0.5f * pitch_deg * IMU_FILTER_DEG_TO_RAD;
    float y = 0.5f * yaw_deg * IMU_FILTER_DEG_TO_RAD;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    float cy = cosf(y), sy = sinf(y);
    drv_imu_quat_t q = {
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy
    };
    imu_filter_quat_normalize(&q);
    imu->mounting_quat = q;
    return 1U;
}

void drv_imu_mag_default_config(drv_imu_mag_config_t *config)
{
    if (!config) return;
    memset(config, 0, sizeof(*config));
    for (uint8_t i = 0U; i < 3U; ++i) config->correction[i][i] = 1.0f;
    config->sensor_to_imu.q0 = 1.0f;
    config->tau_s = 9.0f;
    config->max_rate_deg_s = 5.0f;
    config->min_field_uT = 10.0f;
    config->max_field_uT = 100.0f;
    config->norm_tolerance = 0.2f;
    config->dip_tolerance_deg = 15.0f;
    config->timeout_ms = 100U;
    config->enabled = 1U;
}

uint8_t drv_imu_mag_configure(drv_imu_t *imu, const drv_imu_mag_config_t *config)
{
    if (!imu || !config) return 0U;
    drv_imu_mag_config_t c = *config;
    float offset[3] = {c.offset_uT.x, c.offset_uT.y, c.offset_uT.z};
    float qnorm = c.sensor_to_imu.q0*c.sensor_to_imu.q0
        + c.sensor_to_imu.q1*c.sensor_to_imu.q1
        + c.sensor_to_imu.q2*c.sensor_to_imu.q2 + c.sensor_to_imu.q3*c.sensor_to_imu.q3;
    if (!imu_filter_vec_valid(offset) || !isfinite(qnorm) || qnorm < 1e-6f
        || !imu_filter_positive(c.tau_s) || !imu_filter_positive(c.max_rate_deg_s)
        || !imu_filter_positive(c.min_field_uT) || !isfinite(c.max_field_uT)
        || c.max_field_uT <= c.min_field_uT || !imu_filter_positive(c.norm_tolerance)
        || c.norm_tolerance >= 1.0f || !imu_filter_positive(c.dip_tolerance_deg)
        || c.dip_tolerance_deg >= 90.0f || !isfinite(c.declination_deg)
        || c.timeout_ms == 0U || c.timeout_ms > 1000U
        || c.enabled > 1U || c.calibrated > 1U || c.magnetic_north > 1U) return 0U;
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (!imu_filter_vec_valid(c.correction[i])) return 0U;
    }
    const float *a = c.correction[0], *b = c.correction[1], *d = c.correction[2];
    float det = a[0]*(b[1]*d[2]-b[2]*d[1]) - a[1]*(b[0]*d[2]-b[2]*d[0])
        + a[2]*(b[0]*d[1]-b[1]*d[0]);
    if (!isfinite(det) || det <= 1e-6f) return 0U;
    imu_filter_quat_normalize(&c.sensor_to_imu);
    imu->mag_config = c;
    memset(&imu->mag, 0, sizeof(imu->mag));
    imu->mag.status = !c.enabled ? DRV_IMU_MAG_DISABLED
        : (!c.calibrated ? DRV_IMU_MAG_UNCALIBRATED : DRV_IMU_MAG_NOT_READY);
    return 1U;
}

/** 将航向角差限制到 [-pi, pi]，避免跨越正负 180 度时走长路径。 */
static float imu_heading_wrap(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

uint8_t drv_imu_mag_update(drv_imu_t *imu, const drv_imu_real_t *field_uT,
                           uint32_t sample_ms, uint32_t now_ms)
{
    if (!imu) return 0U;
    const drv_imu_mag_config_t *c = &imu->mag_config;
    drv_imu_mag_state_t *s = &imu->mag;
    if (field_uT && (uint32_t)(now_ms-sample_ms) < c->timeout_ms) {
        s->raw_field = *field_uT;
        s->raw_tick_ms = sample_ms;
    }
    if (!c->enabled) { s->status = DRV_IMU_MAG_DISABLED; return 0U; }
    if (!c->calibrated) { s->status = DRV_IMU_MAG_UNCALIBRATED; return 0U; }
    if (!drv_imu_filter_is_ready(imu)) { s->status = DRV_IMU_MAG_NOT_READY; return 0U; }
    if (!field_uT || (uint32_t)(now_ms-sample_ms) >= c->timeout_ms) {
        s->status = DRV_IMU_MAG_STALE;
        return 0U;
    }
    uint32_t elapsed_ms = sample_ms-s->sample_tick_ms;
    if (s->has_sample && (elapsed_ms == 0U || elapsed_ms >= 0x80000000U)) return 0U;
    float dt = s->has_sample ? fminf((float)(uint32_t)(sample_ms-s->sample_tick_ms)*0.001f, 0.1f) : 0.0f;
    s->sample_tick_ms = sample_ms;
    s->has_sample = 1U;
    s->status = DRV_IMU_MAG_INVALID;
    float raw[3] = {field_uT->x-c->offset_uT.x, field_uT->y-c->offset_uT.y,
                    field_uT->z-c->offset_uT.z};
    float corrected[3] = {0}, sensor[3], earth[3];
    if (!imu_filter_vec_valid(raw)) { ++s->rejected_count; return 0U; }
    for (uint8_t i = 0U; i < 3U; ++i) {
        for (uint8_t j = 0U; j < 3U; ++j) corrected[i] += c->correction[i][j]*raw[j];
    }
    imu_filter_quat_rotate(&c->sensor_to_imu, corrected, sensor);
    s->field = (drv_imu_real_t){sensor[0], sensor[1], sensor[2]};
    float norm = imu_filter_norm(sensor);
    if (!isfinite(norm) || norm < c->min_field_uT || norm > c->max_field_uT) {
        ++s->rejected_count; return 0U;
    }
    /* 六轴四元数将磁场转到重力已对齐的世界系，水平投影用于航向观测。 */
    imu_filter_quat_rotate(&imu->quat, sensor, earth);
    float horizontal = hypotf(earth[0], earth[1]);
    if (!imu_filter_vec_valid(earth) || horizontal < 0.1f*norm) {
        ++s->rejected_count; return 0U;
    }
    float dip = atan2f(earth[2], horizontal);
    float heading = atan2f(earth[1], earth[0]);
    if (!s->has_reference) {
        s->reference_norm = norm;
        s->reference_dip = dip;
        s->reference_heading = c->magnetic_north
            ? c->declination_deg*IMU_FILTER_DEG_TO_RAD : heading;
        s->has_reference = 1U;
    }
    if (fabsf(norm-s->reference_norm) > c->norm_tolerance*s->reference_norm
        || fabsf(dip-s->reference_dip) > c->dip_tolerance_deg*IMU_FILTER_DEG_TO_RAD) {
        s->status = DRV_IMU_MAG_DISTURBED;
        ++s->rejected_count;
        return 0U;
    }
    float error = imu_heading_wrap(s->reference_heading-heading-s->delta);
    float step = (1.0f-expf(-dt/c->tau_s))*error;
    float max_step = c->max_rate_deg_s*IMU_FILTER_DEG_TO_RAD*dt;
    s->delta = imu_heading_wrap(s->delta+imu_filter_clip(step, -max_step, max_step));
    s->status = DRV_IMU_MAG_USED;
    ++s->accepted_count;
    return 1U;
}

void drv_imu_get_attitude_quat(const drv_imu_t *imu, drv_imu_quat_t *out)
{
    if (!imu || !out) return;
    float half = 0.5f*imu->mag.delta;
    drv_imu_quat_t correction = {cosf(half), 0.0f, 0.0f, sinf(half)};
    imu_filter_quat_multiply(&correction, &imu->quat, out);
    imu_filter_quat_normalize(out);
}

void drv_imu_get_body_quat(const drv_imu_t *imu, drv_imu_quat_t *out)
{
    if (!imu || !out) return;
    const drv_imu_quat_t inverse_mount = {
        imu->mounting_quat.q0, -imu->mounting_quat.q1,
        -imu->mounting_quat.q2, -imu->mounting_quat.q3
    };
    /* 右乘固定安装旋转的逆：传感器姿态 -> 等效水平机体姿态。
     * 滤波器仍用原传感器系积分/观测，避免把补偿重复注入滤波状态。 */
    drv_imu_quat_t attitude;
    drv_imu_get_attitude_quat(imu, &attitude);
    imu_filter_quat_multiply(&attitude, &inverse_mount, out);
}

void drv_imu_get_body_gyro(const drv_imu_t *imu, drv_imu_real_t *out)
{
    if (!imu || !out) return;
    float sensor[3] = {
        imu->gyro.x - imu->gyro_offset.x,
        imu->gyro.y - imu->gyro_offset.y,
        imu->gyro.z - imu->gyro_offset.z
    };
    /* 零偏与采样都在传感器系，必须先补偿，再一起旋转。
     * 对当前绕 y 轴 -90deg 安装的板子，世界竖直角速度主要来自传感器 x 轴。
     * 只换坐标而不扣零偏，会让 0x122 在静止时仍报告非零 yaw 角速度。 */
    for (unsigned int i = 0U; i < 3U; ++i) {
        if (imu->algorithm == DRV_IMU_ALGO_EKF) sensor[i] -= imu->filter.ekf.bias[i];
        else if (imu->algorithm == DRV_IMU_ALGO_VQF) sensor[i] -= imu->filter.vqf.bias[i];
        else sensor[i] += imu->integral_fb[i];
    }
    float body[3];
    imu_filter_quat_rotate(&imu->mounting_quat, sensor, body);
    out->x = body[0];
    out->y = body[1];
    out->z = body[2];
}

void drv_imu_get_body_acc(const drv_imu_t *imu, drv_imu_real_t *out)
{
    if (!imu || !out) return;
    const float sensor[3] = {imu->acc.x, imu->acc.y, imu->acc.z};
    float body[3];
    imu_filter_quat_rotate(&imu->mounting_quat, sensor, body);
    out->x = body[0];
    out->y = body[1];
    out->z = body[2];
}

void drv_imu_start(drv_imu_t *imu)
{
    uint8_t dummy = 0;
    uint8_t tx[1] = {0};

    /* ── ACC 软复位前的 SPI 唤醒 ── */
    BMI088_ACC_CS_HIGH(imu, imu->bus.acc_cs_ctx);
    imu_delay(imu, 1);
    BMI088_ACC_CS_LOW(imu, imu->bus.acc_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx, &dummy, 1);
    BMI088_ACC_CS_HIGH(imu, imu->bus.acc_cs_ctx);
    imu_delay(imu, 50);

    /* ACC 软复位 */
    acc_write_reg(imu, 0x7E, 0xB6);
    imu_delay(imu, 150);

    /* ACC SPI 唤醒 (第二次) */
    BMI088_ACC_CS_LOW(imu, imu->bus.acc_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx, &dummy, 1);
    BMI088_ACC_CS_HIGH(imu, imu->bus.acc_cs_ctx);
    imu_delay(imu, 10);

    /* ACC 配置: 正常带宽, ODR=1600Hz */
    acc_write_reg(imu, 0x7D, 0x04);     /* PWR_CTRL: 正常模式 */
    imu_delay(imu, 50);
    acc_write_reg(imu, 0x41, 0x01);     /* RANGE: ±6g */
    acc_write_reg(imu, 0x40, BMI088_ACC_CONF_NORMAL_1600_HZ);
    acc_write_reg(imu, 0x53, 0x0A);     /* INT1_IO_CTRL */
    acc_write_reg(imu, 0x58, 0x04);     /* INT_MAP: data ready on INT1 */

    /* ── GYRO 配置 ── */
    gyro_write_reg(imu, 0x14, 0xB6);    /* 软复位 */
    imu_delay(imu, 80);
    gyro_write_reg(imu, 0x0F, 0x00);    /* RANGE: ±2000°/s */
    gyro_write_reg(imu, 0x10, BMI088_GYRO_BW_116_ODR_1000_HZ);
    gyro_write_reg(imu, 0x15, 0x80);    /* INT_CTRL: data ready on INT3 */
    gyro_write_reg(imu, 0x16, 0x0C);
    gyro_write_reg(imu, 0x18, 0x01);    /* INT3_INT4_IO_CONF */
}

void drv_imu_read_acc_raw(drv_imu_t *imu)
{
    uint8_t buf[8];
    uint8_t tx_buf[8] = {0x12 | 0x80, 0, 0, 0, 0, 0, 0, 0};

    BMI088_ACC_CS_LOW(imu, imu->bus.acc_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx_buf, buf, 8);
    BMI088_ACC_CS_HIGH(imu, imu->bus.acc_cs_ctx);

    imu->acc_raw.x = (int16_t)((buf[3] << 8) | buf[2]);
    imu->acc_raw.y = (int16_t)((buf[5] << 8) | buf[4]);
    imu->acc_raw.z = (int16_t)((buf[7] << 8) | buf[6]);
}

void drv_imu_read_gyro_raw(drv_imu_t *imu)
{
    uint8_t tx_buf[7] = {0x02 | 0x80, 0, 0, 0, 0, 0, 0};
    uint8_t rx_buf[7] = {0};

    BMI088_GYRO_CS_LOW(imu, imu->bus.gyro_cs_ctx);
    imu->bus.spi_xfer(imu->bus.spi_ctx, tx_buf, rx_buf, 7);
    BMI088_GYRO_CS_HIGH(imu, imu->bus.gyro_cs_ctx);

    imu->gyro_raw.x = (int16_t)((rx_buf[2] << 8) | rx_buf[1]);
    imu->gyro_raw.y = (int16_t)((rx_buf[4] << 8) | rx_buf[3]);
    imu->gyro_raw.z = (int16_t)((rx_buf[6] << 8) | rx_buf[5]);
}

void drv_imu_data_convert(drv_imu_t *imu)
{
    imu->acc.x = (float)imu->acc_raw.x * imu->acc_lsb_to_g;
    imu->acc.y = (float)imu->acc_raw.y * imu->acc_lsb_to_g;
    imu->acc.z = (float)imu->acc_raw.z * imu->acc_lsb_to_g;

    /* 四元数积分使用国际单位 rad/s；应用层若需要 deg/s 再自行转换。 */
    imu->gyro.x = (float)imu->gyro_raw.x * imu->gyro_lsb_to_radps;
    imu->gyro.y = (float)imu->gyro_raw.y * imu->gyro_lsb_to_radps;
    imu->gyro.z = (float)imu->gyro_raw.z * imu->gyro_lsb_to_radps;
}

void drv_imu_read_temp(drv_imu_t *imu)
{
    uint8_t buf[2];
    buf[0] = acc_read_reg(imu, 0x22);
    buf[1] = acc_read_reg(imu, 0x23);

    uint16_t temp_raw = (uint16_t)((buf[0] << 3) | (buf[1] >> 5));
    imu->temperature = (float)temp_raw * 0.125f + 23.0f;
}

void drv_imu_mahony_update(drv_imu_t *imu, float dt)
{
    float gyr[3], acc[3];
    if (!imu_filter_get_sample(imu, dt, gyr, acc)) return;
    drv_imu_set_algorithm(imu, DRV_IMU_ALGO_MAHONY);

    float q0 = imu->quat.q0, q1 = imu->quat.q1;
    float q2 = imu->quat.q2, q3 = imu->quat.q3;

    float gx = gyr[0], gy = gyr[1], gz = gyr[2];
    float ax = acc[0], ay = acc[1], az = acc[2];

    /* 归一化加速度计 */
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!imu_filter_vec_valid(acc) || !isfinite(norm) || norm < 1e-6f) {
        for (unsigned int i = 0U; i < 3U; ++i) gyr[i] += imu->integral_fb[i];
        imu_filter_quat_integrate(&imu->quat, gyr, dt);
        return;
    }
    ax /= norm;
    ay /= norm;
    az /= norm;

    /* 估计重力方向 (由四元数) */
    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    /* 误差 = 测量 × 估计 的叉积 */
    float ex = (ay * vz - az * vy);
    float ey = (az * vx - ax * vz);
    float ez = (ax * vy - ay * vx);

    /* PI 补偿 */
    imu->integral_fb[0] += ex * DRV_IMU_MAHONY_KI * dt;
    imu->integral_fb[1] += ey * DRV_IMU_MAHONY_KI * dt;
    imu->integral_fb[2] += ez * DRV_IMU_MAHONY_KI * dt;

    gx += DRV_IMU_MAHONY_KP * ex + imu->integral_fb[0];
    gy += DRV_IMU_MAHONY_KP * ey + imu->integral_fb[1];
    gz += DRV_IMU_MAHONY_KP * ez + imu->integral_fb[2];

    /* 四元数积分 (一阶龙格-库塔) */
    float d2 = 0.5f * dt;
    imu->quat.q0 += (-q1 * gx - q2 * gy - q3 * gz) * d2;
    imu->quat.q1 += ( q0 * gx + q2 * gz - q3 * gy) * d2;
    imu->quat.q2 += ( q0 * gy - q1 * gz + q3 * gx) * d2;
    imu->quat.q3 += ( q0 * gz + q1 * gy - q2 * gx) * d2;

    /* 归一化 */
    norm = sqrtf(imu->quat.q0 * imu->quat.q0 +
                 imu->quat.q1 * imu->quat.q1 +
                 imu->quat.q2 * imu->quat.q2 +
                 imu->quat.q3 * imu->quat.q3);
    if (norm < 1e-6f) return;
    imu->quat.q0 /= norm;
    imu->quat.q1 /= norm;
    imu->quat.q2 /= norm;
    imu->quat.q3 /= norm;
}

void drv_imu_quat_to_euler(drv_imu_t *imu)
{
    if (!imu) return;
    drv_imu_quat_t body_quat;
    drv_imu_get_body_quat(imu, &body_quat);
    switch (imu->euler_mode) {
        case DRV_IMU_EULER_ZYX:
            euler_zyx(&body_quat, &imu->euler);
            break;
        case DRV_IMU_EULER_YXZ:
            euler_yxz(&body_quat, &imu->euler);
            break;
        default:
            euler_xyz(&body_quat, &imu->euler);
            break;
    }
}

void drv_imu_calibrate_gyro(drv_imu_t *imu, uint16_t sample_count)
{
    float sum[3] = {0};

    if (!imu || sample_count == 0U) {
        return;
    }

    for (uint16_t i = 0; i < sample_count; i++) {
        drv_imu_read_gyro_raw(imu);
        drv_imu_data_convert(imu);

        sum[0] += imu->gyro.x;
        sum[1] += imu->gyro.y;
        sum[2] += imu->gyro.z;

        imu_delay(imu, 1);
    }

    imu->gyro_offset.x = sum[0] / sample_count;
    imu->gyro_offset.y = sum[1] / sample_count;
    imu->gyro_offset.z = sum[2] / sample_count;

    imu->acc_offset.x = 0.0f;
    imu->acc_offset.y = 0.0f;
    imu->acc_offset.z = 0.0f;
    drv_imu_reset_filter(imu);
}

void drv_imu_initial_alignment(drv_imu_t *imu)
{
    if (!imu) return;
    float ax = imu->acc.x - imu->acc_offset.x;
    float ay = imu->acc.y - imu->acc_offset.y;
    float az = imu->acc.z - imu->acc_offset.z;

    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(norm) || norm < 0.1f) return;
    ax /= norm; ay /= norm; az /= norm;

    float initial_roll  = atan2f(ay, az);
    float initial_pitch = -asinf(imu_filter_clip(ax, -1.0f, 1.0f));
    float initial_yaw   = 0.0f;

    float cr = cosf(initial_roll * 0.5f);
    float sr = sinf(initial_roll * 0.5f);
    float cp = cosf(initial_pitch * 0.5f);
    float sp = sinf(initial_pitch * 0.5f);
    float cy = cosf(initial_yaw * 0.5f);
    float sy = sinf(initial_yaw * 0.5f);

    imu->quat.q0 = cr * cp * cy + sr * sp * sy;
    imu->quat.q1 = sr * cp * cy - cr * sp * sy;
    imu->quat.q2 = cr * sp * cy + sr * cp * sy;
    imu->quat.q3 = cr * cp * sy - sr * sp * cy;

    drv_imu_reset_filter(imu);
}

void drv_imu_calibrate_pose(drv_imu_t *imu)
{
    /* 记录当前欧拉角作为零位偏置 (调用前需先调用 quat_to_euler) */
    imu->euler_offset.pitch = imu->euler.pitch;
    imu->euler_offset.roll  = imu->euler.roll;
    imu->euler_offset.yaw   = imu->euler.yaw;
}

void drv_imu_restart(drv_imu_t *imu)
{
    acc_write_reg(imu, 0x7E, 0xB6);    /* ACC 软复位 */
    gyro_write_reg(imu, 0x14, 0xB6);   /* GYRO 软复位 */

    imu_delay(imu, 100);

    /* 恢复初始对准 */
    imu->quat.q0 = 1.0f;
    imu->quat.q1 = 0.0f;
    imu->quat.q2 = 0.0f;
    imu->quat.q3 = 0.0f;
    drv_imu_reset_filter(imu);

    drv_imu_start(imu);
}
