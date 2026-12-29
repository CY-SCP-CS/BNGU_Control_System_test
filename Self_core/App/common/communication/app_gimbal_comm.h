/**
 * @file    app_gimbal_comm.h
 * @brief   云台 CAN1 板间通信协议：接收控制指令，发送云台状态反馈
 * @note    云台坐标系：前为 x、左为 y、上为 z；yaw 左转为正，pitch 下转为正。
 *          多字节数据按小端序编码；STM32F4 可直接复制整数和 float 字节。
 */
#ifndef APP_GIMBAL_COMM_H
#define APP_GIMBAL_COMM_H

#include "lib_typedef.h"

#define APP_GIMBAL_CAN_ID_RADAR_SPEED          0x120U  // 雷达/上位机底盘速度指令。
#define APP_GIMBAL_CAN_ID_SPEED_NO_SHOOT       0x121U  // 无射击云台增量角度指令。
#define APP_GIMBAL_CAN_ID_SPEED_FEEDBACK       0x122U  // 云台角速度反馈。
#define APP_GIMBAL_CAN_ID_ANGLE_NO_SHOOT       0x123U  // 绝对角度，不改变发射状态。
#define APP_GIMBAL_CAN_ID_ANGLE_FEEDBACK       0x124U  // 云台绝对角度反馈。
#define APP_GIMBAL_CAN_ID_SPEED_SHOOT          0x125U  // 带射击云台增量角度指令。
#define APP_GIMBAL_CAN_ID_SHOOT_FEEDBACK       0x126U  // 发射机构状态反馈。
#define APP_GIMBAL_CAN_ID_ANGLE_SHOOT          0x127U  // 绝对角度并请求发射。
#define APP_GIMBAL_CAN_ID_SHOOT_CMD            0x129U  // 发射机构控制指令，DLC 为 4。
#define APP_GIMBAL_CAN_ID_ANGLE_FEEDBACK_V2    0x130U  // 预留的角度反馈 V2。
#define APP_GIMBAL_CAN_ID_IMU_QUATERNION       0x233U  // 云台控制姿态四元数反馈（保留原宏名）。
#define APP_GIMBAL_CAN_ID_FUSED_YAW_PITCH      0x139U  // 融合欧拉角 yaw/pitch 反馈。
#define APP_GIMBAL_CAN_ID_TEST                0x300U  // 通信测试序列号与微秒时间戳。
#define APP_GIMBAL_CAN_ID_DM_IMU_REQUEST       0x31U   // 预留的达妙 IMU 请求。
#define APP_GIMBAL_CAN_ID_DM_IMU_RESPONSE      0x39U   // 预留的达妙 IMU 响应。
#define APP_GIMBAL_ANGLE_SHOOT_TARGET_DETECTED 0xFFFFU // 角度射击协议的目标检测标志。

/** 0x120 底盘速度指令；vx/vy 为云台坐标系，转为底盘坐标系后发给底盘。 */
typedef struct {
    int16_t vx;        // 云台坐标系 x 方向速度，单位 mm/s。
    int16_t vy;        // 云台坐标系 y 方向速度，单位 mm/s。
    int16_t vz;        // 底盘 z 轴角速度 ÷ 0.001 rad/s，逆时针为正。
    int16_t power_pct; // 功率百分比 × 100，当前由底盘协议保留。
} app_gimbal_radar_cmd_t;

/** 0x121、0x125 云台增量角度指令。 */
typedef struct {
    float yaw_inc;     // yaw 角度增量，单位 rad，左转为正。
    float pitch_inc;   // pitch 角度增量，单位 rad，下转为正。
} app_gimbal_speed_cmd_t;

/** 0x123、0x127 云台绝对角度指令；仅 0x127 可请求摩擦轮和拨弹轮正转。 */
typedef struct {
    float yaw_abs;     // 云台 yaw 绝对角度，单位 rad，与 0x124 同基准，左转为正。
    float pitch_abs;   // 云台 pitch 绝对角度，单位 rad，与 0x124 同基准，下转为正。
} app_gimbal_angle_cmd_t;

/** 0x129 发射机构控制指令的有效字段。 */
typedef struct {
    uint8_t shoot_switch; // 摩擦轮和拨弹盘模式：00/FF 组合见通信协议。
    uint8_t retreat;      // 预留控制字节。
} app_gimbal_shoot_cmd_t;

/** 云台板接收并解包后的完整控制数据。 */
typedef struct {
    app_gimbal_radar_cmd_t radar_speed;    // 0x120。
    app_gimbal_speed_cmd_t speed_no_shoot; // 0x121。
    app_gimbal_angle_cmd_t angle_no_shoot; // 0x123。
    app_gimbal_speed_cmd_t speed_shoot;    // 0x125。
    app_gimbal_angle_cmd_t angle_shoot;    // 0x127。
    app_gimbal_shoot_cmd_t shoot;          // 0x129。
} app_gimbal_comm_rx_t;

/** S2 三挡输入源；遥控器的物理挡位从上到下为 1、3、2。 */
typedef enum {
    APP_GIMBAL_INPUT_DBUS  = 1U, // S2 上挡：使用遥控器。
    APP_GIMBAL_INPUT_CAN   = 3U, // S2 中挡：使用 CAN 上位机指令。
    APP_GIMBAL_INPUT_ESTOP = 2U  // S2 下挡：急停。
} app_gimbal_input_source_t;

/** 遥控器采样值，通信层只归一化，不乘各机构的速度上限。 */
typedef struct {
    app_gimbal_input_source_t source;     // 当前 S2 选择的控制源。
    float chassis_vx_norm;                 // ch0 归一化后的底盘 x 指令，范围 [-1, 1]。
    float chassis_vy_norm;                 // ch1 归一化后的底盘 y 指令，范围 [-1, 1]。
    float chassis_omega_norm;              // 拨轮归一化后的底盘角速度指令，范围 [-1, 1]。
    float yaw_rate_norm;                   // ch2 归一化后的 yaw 角速度指令，范围 [-1, 1]。
    float pitch_rate_norm;                 // ch3 归一化后的 pitch 角速度指令，范围 [-1, 1]。
    uint8_t launcher_mode;                 // S1 三挡发射机构控制字。
} app_gimbal_dbus_input_t;

/** 接收快照的更新掩码；同一周期可用按位或表示多个新指令。 */
typedef enum {
    APP_GIMBAL_COMM_UPDATE_RADAR_SPEED    = (1U << 0), // 0x120。
    APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT = (1U << 1), // 0x121。
    APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT = (1U << 2), // 0x123。
    APP_GIMBAL_COMM_UPDATE_SPEED_SHOOT    = (1U << 3), // 0x125。
    APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT    = (1U << 4), // 0x127。
    APP_GIMBAL_COMM_UPDATE_SHOOT          = (1U << 5)  // 0x129。
} app_gimbal_comm_update_t;

/**
 * @brief 初始化云台 CAN 接收缓存并注册协议 ID 的回调。
 */
void app_gimbal_comm_init(void);

/**
 * @brief  原子读取全部已解包的云台接收数据。
 * @note   0x123/0x127 只返回最后收到的有效绝对角度帧对应的更新位。
 * @param  rx           输出快照。
 * @param  updated_mask 输出本次读取前收到的更新掩码，读取后清零。
 * @return 1 表示成功；任一输出指针为空时返回 0。
 */
uint8_t app_gimbal_comm_read_rx(app_gimbal_comm_rx_t *rx, uint8_t *updated_mask);

/**
 * @brief  读取 DBUS 并归一化摇杆量，根据 S2 选择控制源。
 * @param  input 输出的遥控器快照。
 * @return 1 表示读取成功；输入指针或 DBUS 数据无效时返回 0。
 */
uint8_t app_gimbal_comm_dbus_rx(app_gimbal_dbus_input_t *input);

/**
 * @brief  在 200 Hz 调度中将待处理的 0x120 转为底盘坐标系并转发。
 * @note   仅当 S2 处于 CAN 挡时转发，避免在 CAN 接收中断中发送 CAN。
 */
void app_gimbal_comm_process(void);

/**
 * @brief  按指定间隔尝试发送 0x300 测试帧，需在周期调度中调用。
 * @param  interval_ms 发送间隔，单位 ms；0 表示暂停发送。
 * @note   data[0..3] 为 uint32_t 序列号，data[4..7] 为 uint32_t 微秒时间戳，均为小端序。
 *         序列号从 1 开始，每次尝试递增；时间戳在提交 BSP 前读取，包含后续排队延迟。
 *         调度延误时不补发；与其他反馈帧共用 CAN1 发送队列。
 */
void app_gimbal_comm_test_tx(uint32_t interval_ms);

/**
 * @brief  发送云台角速度反馈至 0x122。
 * @param  yaw_tar_speed   yaw 角速度，单位 rad/s，左转为正。
 * @param  pitch_tar_speed pitch 角速度，单位 rad/s，下转为正。
 */
void app_gimbal_comm_gyro_tx(float yaw_tar_speed, float pitch_tar_speed);

/**
 * @brief  发送云台绝对角度反馈至 0x124。
 * @param  yaw_angle   yaw 角度，单位 rad，左转为正。
 * @param  pitch_angle pitch 角度，单位 rad，下转为正。
 */
void app_gimbal_comm_angle_tx(float yaw_angle, float pitch_angle);

/**
 * @brief  发送云台控制姿态的 yaw/pitch 欧拉角至 0x139。
 * @param  yaw_deg   与控制反馈、0x124 同源的 yaw，单位度。
 * @param  pitch_deg 与控制反馈、0x124 同源的 pitch（含编码器补偿），单位度。
 * @note   单帧 DLC=8；两个 IEEE-754 float32 按小端序排列。不发送 roll。
 */
void app_gimbal_comm_fused_yaw_pitch_tx(float yaw_deg, float pitch_deg);

/**
 * @brief  发送预留的角度反馈 V2 至 0x130。
 * @param  yaw      yaw 原始编码值。
 * @param  pitch    pitch 原始编码值。
 * @param  roll     roll 原始编码值。
 * @param  interval 数据间隔或时间字段。
 */
void app_gimbal_comm_angle_tx_v2(uint16_t yaw, uint16_t pitch,
                                 uint16_t roll, uint16_t interval);

/**
 * @brief  发送 8 字节发射机构反馈至 0x126。
 * @param  data 待发送的 8 字节协议数据。
 */
void app_gimbal_comm_shoot_tx(const uint8_t data[8]);

/**
 * @brief  发送缩放后的云台控制姿态四元数至 0x233。
 * @note   哨兵由控制角度按 ZYX（Rz(yaw)*Ry(pitch)*Rx(roll)）生成；含 pitch 编码器补偿。
 * @param  q0 四元数 w 分量 × 30000。
 * @param  q1 四元数 x 分量 × 30000。
 * @param  q2 四元数 y 分量 × 30000。
 * @param  q3 四元数 z 分量 × 30000。
 */
void app_gimbal_comm_quat_tx(int16_t q0, int16_t q1, int16_t q2, int16_t q3);

/* ================= Armored ================= */

#define ARMORED_CAN_ID_GIMBAL_CMD  0x150U  // 云台控制命令
#define ARMORED_CAN_ID_GIMBAL_FEEDBACK  0x151U  // 云台反馈
#define ARMORED_CAN_ID_EXTENSION_CMD  0x152U  // 伸缩控制
#define ARMORED_CAN_ID_LIFT_CMD       0x153U  // 升降控制
#define ARMORED_CAN_ID_AUX_CMD        0x154U  // 舵机、拨盘和加速轮
#define ARMORED_CAN_ID_PC_ATTITUDE  0x161U  // 云台板 IMU 车体姿态
#define ARMORED_CAN_ID_PC_FEEDBACK  0x163U  // 云台角度反馈
#define ARMORED_CAN_ID_PC_CMD       0x165U  // 小电脑控制命令

/**
 * @brief 两板均接收 0x165，底盘板另收 0x151，云台板另收 0x150 和 0x152～0x154。
 * @note HERO 在 CAN1 启动后调用一次。重新初始化后需等待新的有效帧。
 */
void app_armored_comm_init(void);

/** HERO 云台反馈 */
typedef struct {
    float yaw_relative_deg;
    float yaw_relative_dps;

    uint8_t yaw_ready;
    uint8_t imu_ready;
} Armored_gimbal_feedback_t;

/**
 * @brief 获取云台板回传的反馈快照。
 * @note 0x151 小端 int16_t，[0..1] 相对角度 ×100，[2..3] 相对角速度 ×10，
 *       [4] yaw_ready，[5] imu_ready，[6..7] 预留。无首帧时清零输出。
 *       可重复读取，不判断超时。使用角度前还须检查 yaw_ready。
 * @param out 接收云台反馈的结构体。
 * @return 1 表示已收到有效反馈，0 表示未收到或参数无效。
 */
uint8_t app_chassis_armored_gimbal_feedback_rx(Armored_gimbal_feedback_t *out);

/**
 * @brief 通过 CAN1 向底盘板发送云台反馈。
 * @param feedback 云台反馈数据。
 * @return 0 表示提交成功，1 表示参数无效或提交失败。
 */
uint8_t app_gimbal_armored_feedback_tx(const Armored_gimbal_feedback_t *feedback);


/** Armored 云台通信控制模式 */
typedef enum {
    ARMORED_GIMBAL_MODE_STOP           = 0, // 停止输出
    ARMORED_GIMBAL_MODE_WORLD_RATE     = 1, // 世界系角速度
    ARMORED_GIMBAL_MODE_RELATIVE_RATE  = 2, // 相对角速度
    ARMORED_GIMBAL_MODE_WORLD_ANGLE    = 3, // 世界系角度
    ARMORED_GIMBAL_MODE_RELATIVE_ANGLE = 4, // 相对角度
} Armored_gimbal_mode_t;

/** 重装板间通信控制源 */
typedef enum {
    ARMORED_CMD_SOURCE_STOP = 0, // 整车停止
    ARMORED_CMD_SOURCE_DBUS = 1, // 遥控器
    ARMORED_CMD_SOURCE_PC   = 2, // 小电脑
} Armored_cmd_source_t;

/** Armored 云台控制命令 */
typedef struct {
    uint8_t enable;     // 云台使能
    Armored_cmd_source_t source;     // 控制源
    Armored_gimbal_mode_t mode;       // Armored_gimbal_mode_t

    float yaw_target;   // 根据模式为 °/s 或 °
    float pitch_target; // 低头为正，按模式为 °/s 或 °，与编码器同向
} Armored_gimbal_cmd_t;

/**
 * @brief 通过 CAN1 向云台板发送云台控制命令。
 * @param cmd enable 取 0 或 1，mode 取 Armored_gimbal_mode_t 定义的值。
 * @note 0x150 共 8 字节，[0] 使能，[1] 模式，[2..3] Yaw，[4..5] Pitch，[6] source，[7] 预留置零。
 *       两个目标均为小端 int16_t，分辨率 0.01 °/s 或 0.01 °，范围 -327.68～327.67。
 *       source 为 STOP 时发送全零帧。失能或模式为 STOP 时保留控制源并清零其余字段。
 *       参数非法或运动目标非有限、越界时不发帧。
 * @return 0 表示提交成功，1 表示参数无效或提交失败。
 */
uint8_t app_chassis_armored_gimbal_cmd_tx(const Armored_gimbal_cmd_t *cmd);

/**
 * @brief 获取底盘板下发的云台控制命令快照。
 * @note 未收到首帧时清零输出。STOP 也是有效帧。可重复读取，不判断超时。
 * @param out 接收云台命令的结构体。
 * @return 1 表示已收到有效命令，0 表示未收到或参数无效。
 */
uint8_t app_gimbal_armored_cmd_rx(Armored_gimbal_cmd_t *out);

/** 龙门架通信模式，伸缩和升降分别选择。 */
typedef enum {
    ARMORED_GANTRY_MODE_STOP     = 0, // 零电流
    ARMORED_GANTRY_MODE_RATE     = 1, // 零速保持目标
    ARMORED_GANTRY_MODE_POSITION = 2
} Armored_gantry_mode_t;

/** 0x152 伸缩命令。 */
typedef struct {
    Armored_gantry_mode_t mode;
    float speed_rpm;      // RATE，伸出为正
    int32_t target_count; // POSITION，转子累计计数
    float max_speed_rpm;  // POSITION，正的规划速度上限
} Armored_extension_cmd_t;

/**
 * @brief 云台板读取最近一次有效的伸缩命令（0x152），不检查超时。
 * @param out 接收命令快照。RATE 读取 speed_rpm，POSITION 读取 target_count 和 max_speed_rpm。
 * @return 已收到有效帧返回 1，未收到时清零输出并返回 0，空指针返回 0。
 */
uint8_t app_gimbal_armored_extension_cmd_rx(Armored_extension_cmd_t *out);

/**
 * @brief 底盘板通过 CAN1 向云台板发送伸缩命令（0x152）。
 * @param cmd RATE 指定转速，POSITION 指定目标计数和最大规划转速，STOP 请求零电流。
 * @return 提交成功返回 0，参数无效或提交失败返回 1。
 */
uint8_t app_chassis_armored_extension_cmd_tx(const Armored_extension_cmd_t *cmd);

/** 0x153 升降命令。 */
typedef struct {
    Armored_gantry_mode_t mode;
    float speed_rpm;      // RATE，上升为正
    int32_t target_count; // POSITION，直接给定位置
} Armored_lift_cmd_t;

/**
 * @brief 底盘板通过 CAN1 向云台板发送升降命令（0x153）。
 * @param cmd RATE 指定转速，POSITION 直接指定目标计数，STOP 请求零电流。
 * @return 提交成功返回 0，参数无效或提交失败返回 1。
 */
uint8_t app_chassis_armored_lift_cmd_tx(const Armored_lift_cmd_t *cmd);

/**
 * @brief 云台板读取最近一次有效的升降命令（0x153），不检查超时。
 * @param out 接收命令快照。RATE 读取 speed_rpm，POSITION 读取 target_count。
 * @return 已收到有效帧返回 1，未收到时清零输出并返回 0，空指针返回 0。
 */
uint8_t app_gimbal_armored_lift_cmd_rx(Armored_lift_cmd_t *out);

/** 0x154 辅助机构命令。三个使能均为 0/1，B1 预留置零。 */
typedef struct {
    uint8_t servo_enable;    // B0，仅控制是否更新 PWM
    uint16_t pulse1_us;      // B2～3，500～1500 μs
    uint16_t pulse2_us;      // B4～5，500～1500 μs
    uint8_t feeder_enable;   // B6，拨盘使能
    uint8_t friction_enable; // B7，加速轮使能
} Armored_aux_cmd_t;

/**
 * @brief 底盘板通过 CAN1 向云台板发送辅助机构命令（0x154）。
 * @param cmd servo_enable 为 1 时校验两路脉宽，为 0 时忽略脉宽，仍发送 B6、B7。
 * @return 提交成功返回 0，参数无效或提交失败返回 1。
 */
uint8_t app_chassis_armored_aux_cmd_tx(const Armored_aux_cmd_t *cmd);

/**
 * @brief 云台板读取最近一次有效的辅助机构命令（0x154），不检查超时。
 * @param out 接收命令快照。servo_enable 为 0 时仅跳过 PWM 更新。
 * @return 已收到有效帧返回 1，未收到时清零输出并返回 0，空指针返回 0。
 */
uint8_t app_gimbal_armored_aux_cmd_rx(Armored_aux_cmd_t *out);

/** 0x165 标准帧，DLC=8。小端 int16_t， [0..1] Yaw 增量、[2..3] Pitch 增量（mrad），
 *  [4..5] 底盘角速度（mrad/s），[6..7] 预留。解包后使用 rad 和 rad/s。 */
typedef struct {
    float yaw_delta_rad;    // Yaw 角度增量，rad，编码器增大为正
    float pitch_delta_rad;  // Pitch 角度增量，rad，低头为正
    float chassis_wz;       // 底盘角速度，rad/s，逆时针为正
} Armored_pc_cmd_t;

/**
 * @brief 获取并消费一帧新的小电脑控制命令。
 * @param out 接收小电脑控制命令。
 * @return 1 表示取得新命令，0 表示无新命令或参数无效。
 * @note 只保留最新一帧，成功读取后清除更新标志。返回 0 时不修改 out。
 *       仅在返回 1 时使用角度增量。此接口不判断通信超时或控制授权。
 */
uint8_t app_armored_pc_cmd_take(Armored_pc_cmd_t *out);

/**
 * @brief 读取 0x165 中持续有效的底盘角速度，不消费云台增量。
 * @param timeout_ms 从 CAN 接收时刻起算的有效期，单位 ms。
 * @return 逆时针为正的角速度（rad/s），无帧或过期时返回零。
 */
float app_armored_pc_chassis_wz(uint32_t timeout_ms);

/** 0x161：车体姿态，小端 i16 mrad × 3、有效位、周期序号。 */
typedef struct {
    float yaw_rad;
    float pitch_rad;
    float roll_rad;
    uint8_t valid;
    uint8_t sequence;
} Armored_pc_attitude_t;

uint8_t app_gimbal_armored_pc_attitude_tx(const Armored_pc_attitude_t *attitude);

/** 0x163 角度反馈，DLC=8。小端 float32，[0..3] Yaw，[4..7] Pitch，单位 rad。 */
typedef struct {
    float yaw_rad;    // Yaw 世界系角度，rad，编码器增大为正
    float pitch_rad;  // Pitch 相对机械中心角度，rad，低头为正
} Armored_pc_feedback_t;

/**
 * @brief 云台板向小电脑发送实际角度反馈。
 * @param feedback 云台相对机械中心的实际角度。
 * @return 0 表示提交成功，1 表示参数无效或提交失败。
 */
uint8_t app_gimbal_armored_pc_feedback_tx(const Armored_pc_feedback_t *feedback);

/**
 * @brief 清除小电脑缓存命令及更新标志。
 * @note 用于控制模式切换，避免执行旧命令。
 */
void app_armored_pc_cmd_clear(void);

#endif
