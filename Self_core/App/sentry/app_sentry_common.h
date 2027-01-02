/**
 * @file    app_sentry_common.h
 * @brief   哨兵共享配置：机构参数、CAN 标识和控制模式
 * @note    CAN1 用于底盘、云台和上位机之间的板间通信；CAN2 用于各板本地电机控制。
 */
#ifndef APP_SENTRY_COMMON_H
#define APP_SENTRY_COMMON_H

#include "lib_typedef.h"
#include "lib_math.h"

/* 底盘机械参数，长度单位 mm。 */
#define SENTRY_WHEEL_RADIUS     55.0f  // 舵轮半径。
// 两舵轮转向轴中心实测间距约 460 mm，连线与车体 x 轴成 45°。
#define SENTRY_WHEEL_DIAGONAL 460.0f
#define SENTRY_WHEEL_HALF_TRACK (SENTRY_WHEEL_DIAGONAL * 0.35355339f) // 半对角线的 y 投影
#define SENTRY_WHEEL_HALF_BASE  (SENTRY_WHEEL_DIAGONAL * 0.35355339f) // 半对角线的 x 投影

/* 底盘目标上限。 */
#define SENTRY_CHASSIS_VX_TAR_SPEED_MAX 3000.0f // x 方向最大速度，mm/s。
#define SENTRY_CHASSIS_VY_TAR_SPEED_MAX 3000.0f // y 方向最大速度，mm/s。
#define SENTRY_CHASSIS_VW_TAR_SPEED_MAX 10.0f   // 最大角速度，rad/s。
#define SENTRY_CHASSIS_TAR_POWER        100.0f  // 功率计闭环目标功率，W。
#define SENTRY_CHASSIS_ESTOP            (-32768) // 0x111 的 vx 急停保留值。

/* 速度斜坡：平移按二维速度增量模长限制，旋转独立限制，1 kHz 更新。
 * 普通减速、换向同样经过斜坡；减速限值独立设置，急停立即清零。加减速度须大于 0。
 * 以下为实车试调起点，减小更柔和、增大更跟手。
 */
#ifndef SENTRY_CHASSIS_RAMP_ENABLE
#define SENTRY_CHASSIS_RAMP_ENABLE 1
#endif
#define SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 6000.0f // 平移加速度，mm/s^2。
#if defined(CURRENT_BOARD) && defined(BOARD_GIMBAL) && CURRENT_BOARD == BOARD_GIMBAL
#define SENTRY_CHASSIS_LINEAR_DECEL_MM_S2 12000.0f // 平移减速度，mm/s^2。
#else
#define SENTRY_CHASSIS_LINEAR_DECEL_MM_S2 5000.0f // 平移减速度，mm/s^2。
#endif
#define SENTRY_CHASSIS_ANGULAR_ACCEL_RAD_S2 20.0f // 旋转加速度，rad/s^2。
#define SENTRY_CHASSIS_ANGULAR_DECEL_RAD_S2 40.0f // 旋转减速度，rad/s^2。

/* 明显自转时跳过平移斜坡；旋转加减速斜坡保持。
 * 根据旋转指令及其加减速过程判断，阈值滞回避免中位抖动反复切换。
 */
#define SENTRY_CHASSIS_SPIN_BYPASS_ENABLE 1
#define SENTRY_CHASSIS_SPIN_ENTER_RAD_S 0.5f
#define SENTRY_CHASSIS_SPIN_EXIT_RAD_S  0.3f

/* 舵轮编码器标定参考姿态：左轮 +45°、右轮 -45°。 */
#define SENTRY_SWERVE_0_OFFSET 5760U // 左轮处于 +45° 参考姿态时的编码器值。
#define SENTRY_SWERVE_1_OFFSET 4837U // 右轮处于 -45° 参考姿态时的编码器值。
#define SENTRY_SWERVE_L_CAL_ANGLE (LIB_PI * 0.25f)  // 左轮参考姿态相对车体 x 轴的角度。
#define SENTRY_SWERVE_R_CAL_ANGLE (-LIB_PI * 0.25f) // 右轮参考姿态相对车体 x 轴的角度。
#define SENTRY_STEER_L_DIRECTION  1.0f  // 左舵机逻辑正方向：编码器角度和输出电流共用。
#define SENTRY_STEER_R_DIRECTION 1.0f  // 右舵机逻辑正方向：编码器角度和输出电流共用。

/** 欧拉角，单位 rad。 */
typedef struct {
    float yaw;
    float pitch;
    float roll;
} app_sentry_euler_t;

/** 车体坐标系速度，x/y 单位 mm/s，w 单位 rad/s。 */
typedef struct {
    float vx_speed; // x 方向速度，向前为正。
    float vy_speed; // y 方向速度，向左为正。
    float vw_speed; // 绕 z 轴角速度，逆时针为正。
} app_sentry_chassis_speed_t;

/* 云台电机编码器机械零位和正方向。 */
#define SENTRY_GIMBAL_L_YAW_ZERO 3463U // 大 yaw 机械零位编码器值。
#define SENTRY_GIMBAL_S_YAW_ZERO 7454U // 小 yaw 相对大 yaw 的机械零位编码器值。
#define SENTRY_GIMBAL_PITCH_ZERO 5487U // pitch 机械零位编码器值。
#define SENTRY_GIMBAL_L_YAW_DIR  1.0f  // 大 yaw 正方向相对底盘坐标的符号。
#define SENTRY_GIMBAL_S_YAW_DIR  1.0f  // 小 yaw 正方向相对大 yaw 的符号。

/* 云台机械与运动限制。 */
#define SENTRY_GIMBAL_S_YAW_MECH_LIMIT  (50.0f * LIB_PI / 180.0f) // 小 yaw 机械极限，rad。
#define SENTRY_GIMBAL_S_YAW_LIMIT       (SENTRY_GIMBAL_S_YAW_MECH_LIMIT - 5.0f * LIB_PI / 180.0f) // 小 yaw 软件工作边界，rad。
#define SENTRY_GIMBAL_S_YAW_SOFT_ZONE   (10.0f * LIB_PI / 180.0f) // 小 yaw 进入软件边界前的减速区，rad。
#define SENTRY_GIMBAL_S_YAW_BRAKE_GAIN  2500.0f                   // 小 yaw 边界速度制动，电流/(rad/s)（6.5 rad/s 外冲在 45° 满额制动，防反打砸 50° 硬限位）。
#define SENTRY_GIMBAL_PITCH_MIN         (-35.0f * LIB_PI / 180.0f) // 对地 pitch 目标下限，rad。
#define SENTRY_GIMBAL_PITCH_MAX         (25.0f * LIB_PI / 180.0f)  // 对地 pitch 目标上限，rad。
#define SENTRY_GIMBAL_PITCH_JOINT_MIN   (-35.0f * LIB_PI / 180.0f) // 相对编码器机械零位的关节下限，rad。
#define SENTRY_GIMBAL_PITCH_JOINT_MAX   (25.0f * LIB_PI / 180.0f)  // 相对编码器机械零位的关节上限，rad。
#define SENTRY_GIMBAL_PITCH_SOFT_ZONE   (5.0f * LIB_PI / 180.0f)   // pitch 软限位减速区，rad。
#define SENTRY_GIMBAL_PITCH_SPEED_LPF_HZ 15.0f // pitch 双级速度低通截止频率，Hz（15×15 Hz，45 Hz 增益 220 < 红线 259，支撑 kp=42000/kd=2200）。
#define SENTRY_PITCH_FF_FIRE_MUTE_MS     150U  // 开火及停火余震期间屏蔽 pitch 加速度前馈时长，ms。
/* 阶段 2B Pitch 参数校准（基于 95.7 s 辨识：J_p=118.4, B_visc≈300, 重力均衡 4166~4526 中值 4350）。 */
#define SENTRY_GIMBAL_PITCH_KP           42000.0f // pitch 比例增益（+23.5% 刚度，f_n=3.00 Hz）。
#define SENTRY_GIMBAL_PITCH_KI           20000.0f // pitch 积分增益（保持 f_i=0.076 Hz，破静摩擦快 25%）。
#define SENTRY_GIMBAL_PITCH_KD           2200.0f  // pitch 阻尼增益（ζ=0.558，45 Hz 双级低通增益 220.0）。
#define SENTRY_GIMBAL_PITCH_KFF_G        4350.0f  // pitch 重力前馈（对齐实测 4166~4526 中值，消除 2 s 爬行）。
#define SENTRY_GIMBAL_PITCH_KFF_SPEED    1600.0f  // pitch 目标角速度前馈（约 0.64*(kd+B_visc)，压低扫俯仰滞后 ~65%）。
#define SENTRY_GIMBAL_PITCH_MAX_FF_G     6000.0f  // pitch 重力前馈限幅。
#define SENTRY_GIMBAL_PITCH_MAX_FF_SPEED 4000.0f  // pitch 目标速度前馈电流限幅。
#define SENTRY_GIMBAL_PITCH_MAX_IOUT     3000.0f  // pitch 积分限幅。
#define SENTRY_GIMBAL_I_DEADBAND_RAD     (0.06f * LIB_PI / 180.0f) // pitch 积分微死区，rad（大于单格 0.044°，防粘滑微震）。
#define SENTRY_GIMBAL_I_SEP_LOW_RAD      (1.0f  * LIB_PI / 180.0f) // pitch 全速积分误差上限，rad。
#define SENTRY_GIMBAL_I_SEP_HIGH_RAD     (3.0f  * LIB_PI / 180.0f) // pitch 停止积分误差下限，rad。
/* 阶段 1 双 Yaw 独立 PID、速度前馈与积分分离参数（消除大 yaw 5°~7.7° 卡死与小 yaw 9~13 s 龟爬）。 */
#define SENTRY_GIMBAL_L_YAW_KP           45000.0f                  // 大 yaw 比例增益（+29% 兼顾压低横移惯量偏转）。
#define SENTRY_GIMBAL_L_YAW_KI           15000.0f                  // 大 yaw 积分增益（5° 滞留 1 s 内破滑环静摩擦）。
#define SENTRY_GIMBAL_L_YAW_KD           8500.0f                   // 大 yaw 阻尼增益（匹配高 kp 防停转反冲）。
#define SENTRY_GIMBAL_L_YAW_KFF_SPEED    5500.0f                   // 大 yaw 目标角速度前馈（约 0.65*kd，压低 90°/s 滞后）。
#define SENTRY_GIMBAL_L_YAW_MAX_FF_SPEED 8000.0f                   // 大 yaw 速度前馈电流限幅。
#define SENTRY_GIMBAL_L_YAW_MAX_IOUT     5000.0f                   // 大 yaw 积分限幅（覆盖滑环与线束静摩擦）。
#define SENTRY_GIMBAL_L_YAW_I_DEADBAND_RAD (0.20f * LIB_PI / 180.0f)
#define SENTRY_GIMBAL_L_YAW_I_SEP_LOW_RAD  (5.0f  * LIB_PI / 180.0f)
#define SENTRY_GIMBAL_L_YAW_I_SEP_HIGH_RAD (12.0f * LIB_PI / 180.0f)
#define SENTRY_GIMBAL_S_YAW_KP           36000.0f                  // 小 yaw 比例增益。
#define SENTRY_GIMBAL_S_YAW_KI           20000.0f                  // 小 yaw 积分增益（0.5° 静差破阻由 ~10 s 压至 <1 s）。
#define SENTRY_GIMBAL_S_YAW_KD           2400.0f                   // 小 yaw 阻尼增益（按 sqrt(kp) 同步补阻尼）。
#define SENTRY_GIMBAL_S_YAW_KFF_SPEED    1500.0f                   // 小 yaw 目标角速度前馈（约 0.65*kd）。
#define SENTRY_GIMBAL_S_YAW_MAX_FF_SPEED 3500.0f                   // 小 yaw 速度前馈电流限幅。
#define SENTRY_GIMBAL_S_YAW_MAX_IOUT     3000.0f                   // 小 yaw 积分限幅。
#define SENTRY_GIMBAL_S_YAW_I_DEADBAND_RAD (0.06f * LIB_PI / 180.0f)
#define SENTRY_GIMBAL_S_YAW_I_SEP_LOW_RAD  (1.5f  * LIB_PI / 180.0f)
#define SENTRY_GIMBAL_S_YAW_I_SEP_HIGH_RAD (4.0f  * LIB_PI / 180.0f)
/* 阶段 1B 双 Yaw 横向比力前馈（闭环两点辨识 K_L=+17196、两点闭环插值 K_S=+3000 LSB/g）。 */
#define SENTRY_YAW_LAT_FF_BIAS_LPF_HZ    0.02f    // 慢基线高通截止频率，Hz（τ≈8 s，保留持续横移、消除零偏）。
#define SENTRY_YAW_LAT_FF_DYNAMIC_LPF_HZ 10.0f    // 横向加速度低通截止频率，Hz（压制 >30 Hz 机械振铃，相位仍超前 PID）。
#define SENTRY_YAW_LAT_FF_DEADBAND_G     0.03f    // 软死区，g（>3.5σ 静态噪声，静止输出严格为 0）。
#define SENTRY_YAW_LAT_FF_GAIN_LARGE     17200.0f // 大 yaw 横向加速度前馈增益，电流/g（正号抵消重心偏心惯量力矩）。
#define SENTRY_YAW_LAT_FF_GAIN_SMALL     3000.0f  // 小 yaw 横向加速度前馈增益，电流/g。
#define SENTRY_YAW_LAT_FF_LIMIT_LARGE    10000.0f // 大 yaw 横向加速度前馈限幅（覆盖 0.58 g 持续横移）。
#define SENTRY_YAW_LAT_FF_LIMIT_SMALL    3000.0f  // 小 yaw 横向加速度前馈限幅。
#define SENTRY_YAW_LAT_FF_MUTE_HOLD_MS       250U  // 猛甩头/反打/撞击后横向加速度前馈静默保持时长，ms（覆盖 160 ms 反打过零）。
#define SENTRY_YAW_LAT_FF_MUTE_GYRO_Z_RAD_S  1.0f  // 触发静默的 yaw 角速度阈值，rad/s（横移实测 <=0.20 rad/s，5 倍裕度）。
#define SENTRY_YAW_LAT_FF_MUTE_TAR_SPEED_RAD_S 1.0f // 触发静默的遥控目标角速度阈值，rad/s（反打瞬间 0 ms 提前静默）。
#define SENTRY_YAW_LAT_FF_MUTE_ACC_ERR_G     0.80f // 触发静默的撞击过载阈值 |acc_norm-1|，g（横移 <=0.71 g，撞击 >=1.42 g）。
#define SENTRY_GIMBAL_YAW_LEAD_MAX_RAD       (60.0f * LIB_PI / 180.0f) // 遥控速度模式 yaw 目标最大超前角（40° 即满饱和，60° 留 1.5 倍裕度且永不越 ±180°）。
#define SENTRY_GIMBAL_YAW_TAR_SPEED_MAX 5.0f // yaw 最大目标角速度，rad/s。
#define SENTRY_GIMBAL_PITCH_TAR_SPEED_MAX 5.0f // pitch 最大目标角速度，rad/s。

/* 云台使能前等待有效反馈；运行中丢失反馈时停止输出并重新等待。 */
#define SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS 50U // IMU / 三个云台电机反馈的失效时间（抗 CAN2/滑环瞬态丢帧）。
#define SENTRY_GIMBAL_STARTUP_WAIT_MS     20U // 反馈持续有效后的启动等待时间。
#define SENTRY_VQF_TAU_ACC_NORMAL         3.0f  // 正常态 VQF 加速度计修正时间常数，s。
#define SENTRY_VQF_TAU_ACC_FIRE           30.0f // 连发期间 VQF 加速度计修正时间常数，s（将 6 s 后坐力漂移压到 < 0.05°）。
#define SENTRY_VQF_FIRE_HOLD_MS           300U  // 停火后保持长 tau_acc 的余震时长，ms。
#define SENTRY_VQF_MANEUVER_GYRO_Z_RAD_S  1.5f  // 猛甩头触发长 tau_acc 的 yaw 角速度阈值，rad/s（约 86°/s）。
#define SENTRY_VQF_MANEUVER_ACC_ERR_G     0.10f // 加速度模长偏离 1 g 触发阈值，g（覆盖 >=0.46 g 水平加速与 >=0.1 g 冲击）。
#define SENTRY_VQF_MANEUVER_LAT_ACC_G     0.15f // 去基线横向加速度触发阈值，g（覆盖 0.15 g 以上纯横移，无静态坡度误触发）。

/* CAN 模式下的最低优先级自动巡扫，角度和角速度单位均为 rad、rad/s。 */
#define SENTRY_GIMBAL_SCAN_ENABLE       1U
#define SENTRY_GIMBAL_SCAN_YAW_SPEED    (90.0f * LIB_PI / 180.0f) // 持续左转。
#define SENTRY_GIMBAL_SCAN_PITCH_SPEED  (90.0f * LIB_PI / 180.0f)
#define SENTRY_GIMBAL_SCAN_PITCH_MIN    SENTRY_GIMBAL_PITCH_MIN
#define SENTRY_GIMBAL_SCAN_PITCH_MAX    SENTRY_GIMBAL_PITCH_MAX
#define SENTRY_GIMBAL_CAN_POSE_TIMEOUT_MS 200U
#define SENTRY_CAN_SHOOT_TIMEOUT_MS       200U // 显式正反拨盘必须独立续期。
#define SENTRY_LAUNCHER_RX_TIMEOUT_MS      20U // 发射电机单路反馈有效期，台架起点。
#define SENTRY_LAUNCHER_RECOVERY_MS        20U // 三路连续新鲜后才接受停拨确认。
#ifndef SENTRY_GIMBAL_VOFA_MODE
#define SENTRY_GIMBAL_VOFA_MODE 6 // 0–4 原通道，5 仲裁保护，6 发射输出(拨弹+摩擦)，7 姿态诊断。
#endif

/* 底盘 CAN2 电机反馈和电流帧。 */
#define SENTRY_CAN_CHASSIS_DRIVE_R  0x201U // 右驱动 M3508 反馈。
#define SENTRY_CAN_CHASSIS_DRIVE_L  0x202U // 左驱动 M3508 反馈。
#define SENTRY_CAN_CHASSIS_STEER_L  0x205U // 左转向 GM6020 反馈。1
#define SENTRY_CAN_CHASSIS_STEER_R  0x206U // 右转向 GM6020 反馈。2
#define SENTRY_CAN_CHASSIS_POWER    0x212U // 功率计反馈。
#define SENTRY_CAN_CHASSIS_TX_DRIVE 0x200U // [右驱动、左驱动] 电流帧。
#define SENTRY_CAN_CHASSIS_TX_STEER 0x1FFU // [左转向、右转向] 电流帧。

/* 云台 CAN2 电机反馈和电流帧。 */
#define SENTRY_CAN_GIMBAL_F1        0x201U // 左摩擦轮 M3508 反馈。
#define SENTRY_CAN_GIMBAL_D1        0x202U // 拨弹轮 M2006 反馈。
#define SENTRY_CAN_GIMBAL_F2        0x203U // 右摩擦轮 M3508 反馈。
#define SENTRY_CAN_GIMBAL_L_YAW     0x205U // 大 yaw GM6020 反馈。
#define SENTRY_CAN_GIMBAL_S_YAW     0x206U // 小 yaw GM6020 反馈。
#define SENTRY_CAN_GIMBAL_PITCH     0x207U // pitch GM6020 反馈。
#define SENTRY_CAN_GIMBAL_TX_YAW    0x1FEU // [大 yaw、小 yaw、pitch] 电流帧。
#define SENTRY_CAN_GIMBAL_TX_LAUNCH 0x200U // [左摩擦、拨弹、右摩擦] 电流帧。

#define SENTRY_DISC_TAR_SPEED     400.0f // 拨弹轮目标角速度，rad/s。
/* 阶段 3C 拨弹盘 M2006 刚度、积分分离与自动防卡弹参数（200 Hz 调度，实测 J≈0.220 LSB·s²/rad、T_d≈7.5~10 ms）。 */
#define SENTRY_DISC_KP                    40.0f   // 拨弹盘速度环比例增益（落回临界振荡增益 ~46 以下，脱离 14.4 Hz 半波极限环且发间超调不砍死推力）。
#define SENTRY_DISC_KI                    280.0f  // 拨弹盘速度环积分增益（加快满载积分爬升以贴合 7258 LSB 稳态负载，fc≈28 Hz 处相位滞后仅 2.2°）。
#define SENTRY_DISC_FF_GAIN               1.0f    // 拨弹盘前馈增益。
#define SENTRY_DISC_FF_LIMIT              3000.0f // 拨弹盘前馈限幅。
#define SENTRY_DISC_FF_CURRENT            1000.0f // 拨弹盘正转负载前馈电流（贴合实测空转稳态摩擦 940 LSB，消除空转负积分倒灌）。
#define SENTRY_DISC_MAX_IOUT              7000.0f // 拨弹盘积分限幅。
#define SENTRY_DISC_I_SEP_LOW             200.0f  // 拨弹盘全速积分误差上限，rad/s（正常连发 250~400 rad/s 全速积分）。
#define SENTRY_DISC_I_SEP_HIGH            350.0f  // 拨弹盘停止积分误差下限，rad/s（启转与卡死时不憋积分）。
#define SENTRY_DISC_JAM_SPEED_THRESHOLD   25.0f   // 卡弹判定转速阈值，rad/s（约目标的 6%）。
#define SENTRY_DISC_JAM_CURRENT_THRESHOLD 4000.0f // 卡弹判定指令电流阈值，LSB（约 4 A）。
#define SENTRY_DISC_JAM_STALL_TICKS       30U     // 堵转持续周期数（200 Hz 下 30 = 150 ms，避开 30~50 ms 正常阻力）。
#define SENTRY_DISC_JAM_REV_SPEED         250.0f  // 防卡弹反转脱困目标角速度，rad/s（80 ms 反转约 32°，~0.7 个弹槽）。
#define SENTRY_DISC_JAM_REV_FF            2000.0f // 防卡弹反转前馈电流，LSB。
#define SENTRY_DISC_JAM_REV_TICKS         16U     // 防卡弹反转持续周期数（200 Hz 下 16 = 80 ms）。
#define SENTRY_DISC_JAM_COOLDOWN_TICKS    20U     // 脱困恢复正转后的冷却周期数（200 Hz 下 20 = 100 ms，留出重加速窗口）。
#define SENTRY_FRICTION_TAR_SPEED 700.0f // 摩擦轮目标角速度，rad/s。
#define SENTRY_FRICTION_KP        40.0f  // 摩擦轮速度环比例增益（τ≈31 ms < 45 ms 射频间隔，实测辨识 J≈1.24）。
#define SENTRY_FRICTION_KI        80.0f  // 摩擦轮速度环积分增益（连发快速补足稳态跌落、停火 <0.7 s 回落 700）。
#define SENTRY_FRICTION_CURRENT_MAX 10000.0f // 摩擦轮输出限幅（防高 kp 启转电流冲击 24V 总线）。
#define SENTRY_FRICTION_FF_GAIN   0.08f  // 摩擦轮实测空载速度前馈增益，电流/(rad/s)（700 rad/s 空载约 56）。
#define SENTRY_FRICTION_FF_LIMIT  3000.0f // 摩擦轮速度前馈电流限幅。
#define SENTRY_FRICTION_BRAKE_CURRENT_MAX 2500.0f // 停火主动刹车电流上限，防再生反灌冲击引发云台复位。
#define SENTRY_FRICTION_FIRE_LOAD_FF      0.0f    // 供弹持续负载前馈（默认 0 防发间空载飙高，Watch 可在线调）。
#define SENTRY_FRICTION_MAX_IOUT          550.0f  // 摩擦轮积分限幅（连发补足负载，空载抬升 <= 550/40 ≈ 13 rad/s）。
#define SENTRY_FRICTION_I_SEP_LOW         50.0f   // 摩擦轮全速积分误差上限，rad/s。
#define SENTRY_FRICTION_I_SEP_HIGH        120.0f  // 摩擦轮停止积分误差下限，rad/s（消除启转阶段积分饱和超调）。
#define SENTRY_FRICTION_READY_ENTER_MIN   0.92f   // 启动放行下限比例（双轮各自 >= 92%）。
#define SENTRY_FRICTION_READY_ENTER_MAX   1.03f   // 启动放行上限比例（双轮各自 <= 103%）。
#define SENTRY_FRICTION_READY_ENTER_DIFF  30.0f   // 启动放行双轮最大差速，rad/s。
#define SENTRY_FRICTION_READY_HOLD_MIN    0.88f   // 连发中维持下限比例（滞回防单发掉速断流）。
#define SENTRY_FRICTION_READY_HOLD_MAX    1.05f   // 连发中维持上限比例。
#define SENTRY_FRICTION_READY_HOLD_DIFF   45.0f   // 连发中双轮最大差速，rad/s。
#define SENTRY_FRICTION_STOP_DELAY_TICKS  40U     // 停火后摩擦轮延时关停周期数（200 Hz 下 40 = 200 ms）。
#define SENTRY_FRICTION_IMPACT_DROP_THRESHOLD 4.0f // 5 ms 内转速突降检测阈值，rad/s。
#define SENTRY_FRICTION_IMPACT_GAIN 50.0f // 掉速冲击补偿增益，电流/(rad/s)。
#define SENTRY_FRICTION_IMPACT_LIMIT 3000.0f // 掉速冲击补偿电流限幅。
#define SENTRY_FRICTION_IMPACT_DECAY 0.65f // 每个 200 Hz 控制周期的补偿衰减系数（快收防回弹超调）。

/** 云台接收指令的控制方式。 */
typedef enum {
    APP_SENTRY_GIMBAL_MODE_INC_ANGLE = 1U, // 增量角度模式。
    APP_SENTRY_GIMBAL_MODE_SPEED = 2U, // 速度模式。
    APP_SENTRY_GIMBAL_MODE_ABS_ANGLE = 3U  // 绝对角度模式。
} app_sentry_gimbal_mode_t;

/** 发射机构控制方式。 */
typedef enum {
    APP_SENTRY_FIRE_OFF = 1U, // 摩擦轮和拨弹轮均停止。
    APP_SENTRY_FIRE_ON = 2U, // 摩擦轮和拨弹轮正转。
    APP_SENTRY_FIRE_FIR = 3U, // 摩擦轮转动，拨弹轮停止。
    APP_SENTRY_FIRE_REVERSE = 4U  // 摩擦轮转动，拨弹轮反转。
} app_sentry_fire_mode_t;

#endif
