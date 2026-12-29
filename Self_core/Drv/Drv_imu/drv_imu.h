/**
 * @file    drv_imu.h
 * @brief   BMI088 六轴 IMU 驱动 (纯逻辑层)
 * @note    通过函数指针解耦 SPI 访问, 不依赖 BSP / HAL
 *          六轴姿态核心可叠加磁航向校正，支持固定安装旋转与三种欧拉角模式。
 */
#ifndef DRV_IMU_H
#define DRV_IMU_H

#include "lib_typedef.h"
// ─── 数据类型 ─────────────────────────────────────

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} drv_imu_raw_t;

typedef struct {
    float x;
    float y;
    float z;
} drv_imu_real_t;

typedef struct {
    float q0;   /* 实部 */
    float q1;   /* 虚部 i */
    float q2;   /* 虚部 j */
    float q3;   /* 虚部 k */
} drv_imu_quat_t;

typedef struct {
    float pitch;    /* 俯仰角 (度) */
    float roll;     /* 横滚角 (度) */
    float yaw;      /* 偏航角 (度) */
} drv_imu_euler_t;

// ─── 欧拉角模式 ──────────────────────────────────

/**
 * @enum   drv_imu_euler_mode_t
 * @brief  欧拉角转换模式, 决定万向锁锁哪个轴
 * @note   XYZ → 锁 pitch (默认)
 *         ZYX → 锁 roll
 *         YXZ → 锁 yaw
 */
typedef enum {
    DRV_IMU_EULER_XYZ = 0,  /* 锁 pitch */
    DRV_IMU_EULER_ZYX = 1,  /* 锁 roll  */
    DRV_IMU_EULER_YXZ = 2,  /* 锁 yaw   */
} drv_imu_euler_mode_t;

/** 六轴姿态解算器；滤波器 quat 为传感器系到世界系的旋转，标量在前。 */
typedef enum {
    DRV_IMU_ALGO_MAHONY = 0,
    DRV_IMU_ALGO_EKF    = 1,
    DRV_IMU_ALGO_VQF    = 2,
} drv_imu_algorithm_t;

/** 乘法误差状态 EKF 参数；噪声参数为标准差，不是方差。 */
typedef struct {
    float gyro_noise;            /* 陀螺白噪声密度，rad/s/sqrt(Hz) */
    float bias_noise;            /* 零偏随机游走，rad/s/sqrt(s) */
    float acc_noise;             /* 归一化重力方向测量噪声，无量纲 */
    float initial_attitude_std;  /* 初始姿态误差，rad */
    float initial_bias_std;      /* 初始残余零偏误差，rad/s */
    float acc_rejection;         /* |模长 - 1g| 超过此值则仅预测，g */
    float innovation_gate;       /* 三维创新的 Mahalanobis 距离平方门限 */
    float bias_limit;            /* 残余零偏各轴限幅，rad/s */
} drv_imu_ekf_config_t;

/** VQF 六轴版参数，与作者实现的参数单位保持一致。 */
typedef struct {
    float tau_acc;               /* 惯性系加速度二阶低通时间常数，s */
    float bias_sigma_init;       /* 初始零偏不确定度，deg/s */
    float bias_forgetting_time;  /* 零偏协方差遗忘时间，s */
    float bias_clip;             /* 残余零偏限幅，deg/s */
    float bias_sigma_motion;     /* 运动零偏估计不确定度，deg/s */
    float bias_vertical_forgetting_factor;
    float bias_sigma_rest;       /* 静止零偏估计不确定度，deg/s */
    float rest_min_time;         /* 静止判定所需持续时间，s */
    float rest_filter_tau;       /* 静止检测二阶低通时间常数，s */
    float rest_threshold_gyro;   /* 静止角速度偏差门限，deg/s */
    float rest_threshold_acc;    /* 静止加速度偏差门限，m/s^2 */
    uint8_t motion_bias_enabled;
    uint8_t rest_bias_enabled;
} drv_imu_vqf_config_t;

typedef struct {
    float bias[3];               /* 叠加在 gyro_offset 之后的残余零偏，rad/s */
    float covariance[6][6];      /* 状态顺序：[局部姿态误差，零偏误差] */
    float innovation_squared;    /* 最近一次创新的 Mahalanobis 距离平方 */
    uint8_t acc_used;            /* 最近一次更新是否接受了重力测量 */
} drv_imu_ekf_state_t;

typedef struct {
    drv_imu_quat_t gyr_quat;
    drv_imu_quat_t acc_quat;
    float bias[3];               /* rad/s；不写回静态 gyro_offset */
    float bias_p[9];             /* VQF 内部缩放后的零偏协方差 */
    float last_acc_lp[3];
    float rest_gyr_lp[3];
    float rest_acc_lp[3];
    float rest_deviation[2];     /* 角速度/加速度偏差的模长平方 */
    float rest_time;
    uint8_t rest_detected;

    /* 低截止频率下，二阶滤波系数和历史必须保留 double 精度。 */
    double acc_lp_state[6];
    double rest_gyr_state[6];
    double rest_acc_state[6];
    double motion_r_state[18];
    double motion_bias_state[4];
    double init_time[5];         /* 五组低通的启动平均累计时间，s */
    uint8_t lp_initialized[5];   /* 0：启动平均；1：二阶滤波历史已建立，不用 NaN 作哨兵 */
    double acc_b[3], acc_a[2];
    double rest_b[3], rest_a[2];
    float coeff_dt;
    float coeff_tau_acc;
    float bias_p0, bias_v, bias_motion_w, bias_vertical_w, bias_rest_w;
} drv_imu_vqf_state_t;

/** 磁力计标定与航向校正参数；标定先在磁力计原始坐标系执行。 */
typedef struct {
    drv_imu_real_t offset_uT; // 硬铁偏置，uT。
    float correction[3][3]; // 软铁校正矩阵，无量纲。
    drv_imu_quat_t sensor_to_imu; // 磁力计系到 BMI088 原始系的固定旋转。
    float tau_s; // 航向互补校正时间常数，s。
    float max_rate_deg_s; // 磁校正引入的最大航向变化率，deg/s。
    float min_field_uT, max_field_uT; // 可接受的磁场模长范围，uT。
    float norm_tolerance; // 相对首次接受磁场模长的偏差上限。
    float dip_tolerance_deg; // 相对首次接受磁场倾角的偏差上限，deg。
    float declination_deg; // 期望水平磁场方位角，逆时针为正，deg；仅磁北模式使用。
    uint32_t timeout_ms; // 磁样本有效期，ms。
    uint8_t enabled; // 0=禁用磁校正，1=启用。
    uint8_t calibrated; // 安装轴向及硬/软铁参数经实测确认后置 1。
    uint8_t magnetic_north; // 0=保持首次接受样本时的六轴航向，1=对齐磁北参考。
} drv_imu_mag_config_t;

typedef enum {
    DRV_IMU_MAG_DISABLED = 0,
    DRV_IMU_MAG_UNCALIBRATED,
    DRV_IMU_MAG_NOT_READY,
    DRV_IMU_MAG_STALE,
    DRV_IMU_MAG_INVALID,
    DRV_IMU_MAG_DISTURBED,
    DRV_IMU_MAG_USED
} drv_imu_mag_status_t;

/** 磁航向校正状态；六轴滤波器内部四元数保持独立。 */
typedef struct {
    drv_imu_real_t raw_field; // 最近新鲜的磁力计原始系磁场，uT，供离线标定采集。
    uint32_t raw_tick_ms; // raw_field 的采样时间，ms；相同时间戳不得重复记录。
    drv_imu_real_t field; // 标定并转到 BMI088 系后的磁场，uT。
    float delta; // 施加在世界竖直轴上的航向校正量，rad。
    float reference_heading; // 输出世界系期望的水平磁场方向，rad。
    float reference_norm, reference_dip; // 首次有效磁场的模长与倾角，uT、rad。
    uint32_t sample_tick_ms; // 最近处理过的磁样本时间，ms。
    uint32_t accepted_count, rejected_count;
    uint8_t has_sample, has_reference;
    drv_imu_mag_status_t status;
} drv_imu_mag_state_t;

// ─── 总线函数指针类型 ─────────────────────────────

typedef void (*drv_imu_spi_xfer_t)(void *ctx, const uint8_t *tx,
                                   uint8_t *rx, uint16_t len);
typedef void (*drv_imu_gpio_write_t)(void *ctx, uint8_t state);
typedef void (*drv_imu_delay_t)(uint32_t ms);

typedef struct {
    void               *spi_ctx;
    drv_imu_spi_xfer_t  spi_xfer;

    void               *acc_cs_ctx;
    drv_imu_gpio_write_t acc_cs;

    void               *gyro_cs_ctx;
    drv_imu_gpio_write_t gyro_cs;

    drv_imu_delay_t      delay_ms;
} drv_imu_bus_t;

// ─── IMU 句柄 ─────────────────────────────────────

typedef struct {
    drv_imu_bus_t       bus;
    drv_imu_euler_mode_t euler_mode;

    drv_imu_raw_t   acc_raw;
    drv_imu_raw_t   gyro_raw;

    drv_imu_real_t  acc;            /* g */
    drv_imu_real_t  gyro;           /* rad/s */

    drv_imu_real_t  gyro_offset;
    drv_imu_real_t  acc_offset;

    float           acc_lsb_to_g;
    float           gyro_lsb_to_radps;

    drv_imu_quat_t  quat;           /* 滤波器姿态：传感器系 -> 世界系，不含安装补偿 */
    drv_imu_quat_t  mounting_quat;  /* 固定安装旋转：传感器系 -> 等效水平机体系 */
    drv_imu_mag_config_t mag_config;
    drv_imu_mag_state_t mag;
    drv_imu_euler_t euler;          /* 安装补偿后的机体系姿态，单位度 */
    drv_imu_euler_t euler_offset;   /* 零位偏置, 由 calibrate_pose 记录 */

    float           temperature;

    float           integral_fb[3];  /* Mahony 积分项 */

    drv_imu_algorithm_t algorithm;
    drv_imu_ekf_config_t ekf_config;
    drv_imu_vqf_config_t vqf_config;
    union {
        drv_imu_ekf_state_t ekf;
        drv_imu_vqf_state_t vqf;
    } filter;                       /* 仅保存当前算法的状态，无动态内存 */
} drv_imu_t;

// ─── 接口声明 ─────────────────────────────────────

/**
 * @brief  初始化 IMU
 * @param  imu  IMU 句柄
 * @param  bus  总线配置
 */
void drv_imu_init(drv_imu_t *imu, const drv_imu_bus_t *bus);
/**
 * @brief  启动 IMU
 * @param  imu  IMU 句柄
 */
void drv_imu_start(drv_imu_t *imu);
/**
 * @brief  设置欧拉角模式
 * @param  imu  IMU 句柄
 * @param  mode 欧拉角模式
 */
void drv_imu_set_euler_mode(drv_imu_t *imu, drv_imu_euler_mode_t mode);

/** 设置固定安装角，单位度；q_mount = qz(yaw) * qy(pitch) * qx(roll)。
 *  描述传感器系到等效水平机体系的旋转；水平时传感器 roll=+90 度则设 roll=+90。
 *  初始化默认无安装旋转；成功返回 1，非有限参数返回 0 且不修改实例。
 *  只改变输出坐标，不重置三种滤波器；应在 AHRS 所在上下文或暂停更新时配置。
 */
uint8_t drv_imu_set_mounting(drv_imu_t *imu, float roll_deg, float pitch_deg, float yaw_deg);
/** 默认磁参数：单位软铁矩阵、零偏置、同轴、9 s 时间常数；尚未标定。 */
void drv_imu_mag_default_config(drv_imu_mag_config_t *config);
/** 校验并设置磁参数，清除旧磁参考及校正量；运行前调用，成功返回 1。
 *  calibrated=1 必须由实测标定确认，不能用于跳过未知安装方向及磁畸变。
 */
uint8_t drv_imu_mag_configure(drv_imu_t *imu, const drv_imu_mag_config_t *config);
/** 六轴更新后调用，输入未经标定的磁力计原始系磁场(uT)与采样/当前时间(ms)。
 *  每个时间戳仅处理一次；空输入、超时、异常或磁干扰时保持已有校正量。
 *  返回 1 表示接受了新样本；0 表示重复样本、未标定、未就绪或拒绝。
 */
uint8_t drv_imu_mag_update(drv_imu_t *imu, const drv_imu_real_t *field_uT,
                           uint32_t sample_ms, uint32_t now_ms);
/** 返回磁校正后的传感器系姿态；无磁校正时等于 quat，quat 始终保留六轴解算结果。 */
void drv_imu_get_attitude_quat(const drv_imu_t *imu, drv_imu_quat_t *out);
/** 获取安装补偿后的姿态：q_body = q_mag_delta * quat * conjugate(q_mount)。 */
void drv_imu_get_body_quat(const drv_imu_t *imu, drv_imu_quat_t *out);
/** 获取机体系角速度(rad/s)：扣除 gyro_offset，再应用当前算法的在线零偏补偿。
 *  EKF/VQF 减去 filter.bias；Mahony 加上 integral_fb，最后旋转到安装补偿后的机体系。
 *  不改写原始 gyro、零偏估计或滤波状态。
 */
void drv_imu_get_body_gyro(const drv_imu_t *imu, drv_imu_real_t *out);
/** 获取安装补偿后的机体系加速度(g)，含重力；不改变原始采样或滤波状态。 */
void drv_imu_get_body_acc(const drv_imu_t *imu, drv_imu_real_t *out);

/** 切换算法并重置其内部状态，保留当前姿态及静态零偏；成功返回 1。
 *  同一种算法重复设置不会重置。需在 AHRS 更新所在上下文或停用更新时调用。
 */
uint8_t drv_imu_set_algorithm(drv_imu_t *imu, drv_imu_algorithm_t algorithm);
/** 清除当前算法的历史、协方差和在线零偏，保留当前四元数与配置。 */
void drv_imu_reset_filter(drv_imu_t *imu);
/** 当前算法所需的启动滤波历史是否建立。
 *  VQF 等待已启用的低通完成启动平均，默认约 3 s 新样本；Mahony/EKF 无此等待。
 *  仅表示内部历史就绪，不代表姿态已收敛或传感器在线；上层仍需检查采样新鲜度。
 */
uint8_t drv_imu_filter_is_ready(const drv_imu_t *imu);
/** 统一姿态更新入口；输入取自 acc(g)、gyro(rad/s)，dt 单位 s。
 *  有效 dt 范围 (0, 0.1]；无效 dt/陀螺数据跳过更新。
 *  不包含采样、单位换算和欧拉角转换。
 */
void drv_imu_update(drv_imu_t *imu, float dt);

void drv_imu_ekf_default_config(drv_imu_ekf_config_t *config);
void drv_imu_vqf_default_config(drv_imu_vqf_config_t *config);
/** 校验并应用配置；无效参数返回 0，当前算法匹配时重置滤波历史。
 *  config=NULL 恢复默认值。应在暂停 AHRS 更新时调用。
 */
uint8_t drv_imu_ekf_configure(drv_imu_t *imu, const drv_imu_ekf_config_t *config);
uint8_t drv_imu_vqf_configure(drv_imu_t *imu, const drv_imu_vqf_config_t *config);
/** 运行时动态调整 VQF 的 tau_acc（s），平滑转换二阶滤波状态、不重置四元数；成功返回 1。 */
uint8_t drv_imu_vqf_set_tau_acc(drv_imu_t *imu, float tau_acc_s);
/** 直接调用会自动切换到相应算法，参数约定同 drv_imu_update。 */
void drv_imu_ekf_update(drv_imu_t *imu, float dt);
void drv_imu_vqf_update(drv_imu_t *imu, float dt);

/**
 * @brief  读取加速度计原始数据
 * @param  imu  IMU 句柄
 */
void drv_imu_read_acc_raw(drv_imu_t *imu);
/**
 * @brief  读取陀螺仪原始数据
 * @param  imu  IMU 句柄
 */
void drv_imu_read_gyro_raw(drv_imu_t *imu);
/**
 * @brief  转换 IMU 数据
 * @param  imu  IMU 句柄
 */
void drv_imu_data_convert(drv_imu_t *imu);
/**
 * @brief  读取温度数据
 * @param  imu  IMU 句柄
 */
void drv_imu_read_temp(drv_imu_t *imu);
/**
 * @brief  Mahony 四元数更新
 * @param  imu  IMU 句柄
 * @param  dt   时间间隔 (秒)
 */
void drv_imu_mahony_update(drv_imu_t *imu, float dt);
/**
 * @brief  传感器四元数先做固定安装补偿，再转换机体系欧拉角；不修改滤波器四元数。
 * @param  imu  IMU 句柄
 */
void drv_imu_quat_to_euler(drv_imu_t *imu);
/**
 * @brief  陀螺仪零偏标定
 * @param  imu          IMU 句柄
 * @param  sample_count 样本数量
 */
void drv_imu_calibrate_gyro(drv_imu_t *imu, uint16_t sample_count);
/**
 * @brief  姿态零位标定
 * @param  imu  IMU 句柄
 */
void drv_imu_initial_alignment(drv_imu_t *imu);
/**
 * @brief  姿态零位标定 (记录当前欧拉角为零位偏置)
 * @param  imu  IMU 句柄
 */
void drv_imu_calibrate_pose(drv_imu_t *imu);
/**
 * @brief  重启 IMU (软复位)
 * @param  imu  IMU 句柄
 */
void drv_imu_restart(drv_imu_t *imu);

// ─── Port: BSP 适配 ─────────────────────────────

/**
 * @brief  初始化 BMI088 (BSP 适配版)
 * @param  imu  IMU 句柄
 * @note   内部填充 drv_imu_bus_t, 挂接 SPI1 / PA4(ACC_CS) / PB0(GYRO_CS)
 */
void drv_imu_port_init(drv_imu_t *imu);

/** @brief 启动一次 ACC→GYRO SPI DMA 采样链，返回 1 表示已启动。 */
uint8_t drv_imu_port_async_start(void);

/** @brief 将最近一次完整 DMA 快照复制到 IMU 实例，返回 1 表示有新快照。 */
uint8_t drv_imu_port_snapshot_update(drv_imu_t *imu);

/** @brief 判断异步采样是否在指定时间内产生过完整快照。 */
uint8_t drv_imu_port_is_online(uint32_t timeout_ms);

/** @brief 获取 DMA 忙导致的采样跳过次数。 */
uint32_t drv_imu_port_get_busy_count(void);

/** @brief 获取 DMA 启动、传输或超时错误次数。 */
uint32_t drv_imu_port_get_error_count(void);

/**
 * @brief  启动加热 PWM (TIM10_CH1)
 * @note   调用 HAL_TIM_Base_Start_IT / HAL_TIM_PWM_Start
 */
void drv_imu_port_heater_start(void);

/**
 * @brief  设置加热 PWM 比较值
 * @param  val  比较值
 */
void drv_imu_port_heater_set(uint16_t val);

/**
 * @brief  延时 (毫秒)
 * @param  ms  毫秒数
 */
void drv_imu_port_delay_ms(uint32_t ms);

#endif
