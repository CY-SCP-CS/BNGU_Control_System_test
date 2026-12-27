/**
 * @file    algorithm_cfg.h
 * @brief   各车组共用的算法选项
 */
#ifndef ALGORITHM_CFG_H
#define ALGORITHM_CFG_H

// ========== IMU 姿态算法（枚举定义见 drv_imu.h） ==========
#ifndef IMU_AHRS_ALGORITHM
#define IMU_AHRS_ALGORITHM   DRV_IMU_ALGO_VQF // 可选 EKF、VQF 或 MAHONY。
#endif

#endif
