# BNGU Control System API 参考

本文整理仓库 `Self_core` 的主要公共接口及其使用约定。函数签名以对应 `.h` 文件为准；HAL 和 STM32CubeMX 接口不在此重复。如何选择板型、编译和运行见 [使用文档](USAGE.md)。

## 1. 模块边界

| 层 | 目录 | 职责 |
| --- | --- | --- |
| APP | `Self_core/App` | 控制策略、系统调度和板间协议 |
| DRV | `Self_core/Drv` | 传感器、电机、遥控器、裁判系统和调试输出 |
| BSP | `Self_core/Bsp` | 将 CAN、UART、定时器、SPI 等 HAL 外设封装给驱动 |
| LIB | `Self_core/Lib` | 不依赖硬件的数学、滤波和 PID 算法 |

APP 组织系统调度和机器人控制；公共通信模块会通过 BSP CAN 接口收发板间报文，设备驱动则通过 BSP 适配硬件。LIB 是纯算法模块。CMake 预设或 Keil Target 指定车组和板型，`Self_core/project_cfg.h` 统一引入配置。

## 2. 系统与应用接口

头文件：`app_init.h`、`app_control.h`。

```c
void app_init(void);
void app_control_process(void);
void app_control_1khz(void);
```

`app_init()` 初始化公共外设并按板型选择应用。TIM14 的 1 ms 回调调用 `app_control_1khz()`；主循环调用 `app_control_process()` 执行低频后台工作。哨兵云台的 AHRS 和云台控制运行在 1 kHz，板间转发和发射机构控制运行在 200 Hz。

### 2.1 底盘通信

头文件：`app_chassis_comm.h`。CAN1 应用报文最长为 8 字节；多字节字段按当前 STM32 小端布局发送，`0x129` 发射命令使用 DLC=4。完整 CAN1/CAN2 ID、帧布局和电机组帧顺序见 [CAN 总线 ID 与通信协议](CAN_Protocol.md)。

| ID | 方向 | 数据 |
| --- | --- | --- |
| `0x111` | 底盘接收 | `app_chassis_speed_cmd_t`：`vx`、`vy`，单位 mm/s；`vz`，以 0.001 rad/s 为单位；`power_pct` 为保留字段。 |
| `0x112` | 底盘发送 | 实际功率 `int16_t`，缩放值为功率 × 100，其余字节为 0。 |
| `0x113` | 底盘接收 | `app_chassis_ackermann_cmd_t`：速度和转向角两个 `float`。 |
| `0x115` | 底盘接收 | `app_chassis_follow_cmd_t`：`vx`、`vy`、云台角度 × 1000、保留字段。 |
| `0x119` | 底盘发送 | z 轴角速度 `float`，单位 rad/s。 |

```c
void app_chassis_comm_init(void);
uint8_t app_chassis_comm_read_rx(app_chassis_comm_rx_t *rx);
uint8_t app_chassis_comm_power_tx(int16_t power_x100);
uint8_t app_chassis_comm_omega_tx(float omega_z);
```

接收函数返回 `1` 表示输出快照有效，空指针返回 `0`。两个发送函数返回 `bsp_can_tx()` 的状态，`0` 表示已被发送层接受（可能仍在软件缓冲中），不表示已经获得总线 ACK。

### 2.2 云台通信

头文件：`app_gimbal_comm.h`。本板 CAN1 接收上位机/底盘指令并发送云台反馈。接收回调只更新快照；由控制循环读取，避免在 CAN 中断里运行控制逻辑。

| ID | 方向 | 数据 |
| --- | --- | --- |
| `0x120` | 云台接收并转发 | 4 个 `int16_t` 表示云台坐标系 x/y 速度、z 角速度量化值和保留值。云台就绪且选择 CAN 时才转换并发送 `0x111`。 |
| `0x121`、`0x125` | 云台接收 | 两个 `float`：yaw/pitch 角度增量，单位 rad；后者为带射击指令。 |
| `0x123`、`0x127` | 云台接收 | 两个 `float`：yaw/pitch 绝对角度，单位 rad；`0x123` 不改变发射状态，`0x127` 可触发发射，受 `0x129` 显式模式优先级约束。 |
| `0x129` | 云台接收 | 4 字节控制命令；前两字节为 `shoot_switch`、`retreat`，在本次 CAN 模式内接管发射。 |
| `0x122` | 云台发送 | 两个 `float`：yaw/pitch 角速度，单位 rad/s。 |
| `0x124` | 云台发送 | 两个 `float`：yaw/pitch 角度，单位 rad。 |
| `0x126` | 云台发送 | 8 字节发射机构状态数据。 |
| `0x130` | 云台发送 | 4 个 `uint16_t` 的预留角度反馈格式。 |
| `0x139` | 云台发送 | 与控制和 `0x124` 同源的 yaw、pitch（含编码器补偿）；两个 `float32`，单位度，小端序；不包含 roll。 |
| `0x233` | 云台发送 | 同一组云台控制角度按 ZYX 生成的 w/x/y/z 四元数；4 个 `int16_t`，按 ×30000 缩放。 |

```c
void app_gimbal_comm_init(void);
uint8_t app_gimbal_comm_read_rx(app_gimbal_comm_rx_t *rx,
                                uint8_t *updated_mask);
uint8_t app_gimbal_comm_dbus_rx(app_gimbal_dbus_input_t *input);
void app_gimbal_comm_reset_radar(void);
void app_gimbal_comm_process(void);
void app_gimbal_comm_gyro_tx(float yaw_tar_speed, float pitch_tar_speed);
void app_gimbal_comm_angle_tx(float yaw_angle, float pitch_angle);
void app_gimbal_comm_fused_yaw_pitch_tx(float yaw_deg, float pitch_deg);
void app_gimbal_comm_angle_tx_v2(uint16_t yaw, uint16_t pitch,
                                 uint16_t roll, uint16_t interval);
void app_gimbal_comm_shoot_tx(const uint8_t data[8]);
void app_gimbal_comm_quat_tx(int16_t q0, int16_t q1,
                             int16_t q2, int16_t q3);
```

`app_gimbal_comm_read_rx()` 原子复制最近一次收到的命令，返回自上次读取后的 `APP_GIMBAL_COMM_UPDATE_*` 更新位并清除这些位。`app_gimbal_comm_dbus_rx()` 从本周期的逻辑输入生成哨兵指令。返回值表示遥控在线状态，非空输出始终会写入。离线时仅显式允许的首帧前等待状态可选择 CAN，失联或坏帧时为急停。

`0x123/0x127` 只保留最后收到的有效绝对角度帧对应的更新位。在 CAN 模式下，两者都会更新目标；`0x123` 不改变发射状态，`0x127` 请求摩擦轮、拨弹轮正转。`0x129` 优先于同周期角度帧，并持续控制发射模式，直到再次收到 `0x129` 或退出 CAN；角度帧不会将显式停止重新改为发射。切换控制源时停止沿用旧发射状态、清除接管标志和旧更新，目标对齐到当前姿态；重新进入 CAN 后等待新命令。遥控模式使用映射后的发射模式（默认 S1），急停或未就绪时不发射。

### 2.3 哨兵控制入口

```c
/* app_sentry_gimbal.h */
void app_sentry_gimbal_init(drv_imu_t *imu);
void app_gimbal_ahrs_update(float dt);
void app_sentry_gimbal_ctrl_1khz(void);
void app_sentry_gimbal_chassis_tx_200hz(void);
void app_sentry_gimbal_status_tx_200hz(void);
void app_sentry_launcher_ctrl_200hz(void);

/* app_sentry_chassis.h */
void app_sentry_chassis_init(void);
void app_sentry_chassis_ctrl(void);
const app_sentry_chassis_state_t *app_chassis_get_state(void);
```

`app_gimbal_ahrs_update()` 接受秒为单位的控制周期；当前调度传入 `0.001f`。没有新 DMA 快照时累计周期，拿到新采样后按累计时间更新所选姿态算法，最大积分间隔为 100 ms。底盘状态指针只读，指向模块维护的最新快照。哨兵控制模式、底盘参数和电机 CAN ID 定义在 `app_sentry_common.h`。

`app_sentry_gimbal_ctrl_1khz()` 要求三个云台电机均收到合法首帧，并已消费新 IMU 采样完成融合；以毫秒时间戳检查反馈新鲜度。默认反馈失效时间和连续有效的启动等待时间均为 20 ms，分别由 `SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS`、`SENTRY_GIMBAL_STARTUP_WAIT_MS` 配置。开机、急停退出和反馈故障恢复均先等待，再在零输出周期对齐当前 yaw/pitch，下一周期才执行控制命令。反馈失效时清空输出、PID、速度滤波、巡扫和发射状态；恢复时清除故障期间缓存的旧 CAN 更新，等待新命令。电机回调拒绝非 8 字节帧和超出 13 位范围的编码器值。

云台还要求 `drv_imu_filter_is_ready()` 返回 1 才开始上述启动等待。该接口只报告所选算法需要的低通历史是否完成初始化：VQF 检查加速度低通，以及已启用的运动/静止零偏估计所需低通，默认累计约 3 s 新样本；Mahony/EKF 不需要这段启动平均。返回 1 不等于姿态已经收敛或传感器在线，仍须配合反馈时间戳及数值检查。冷启动和重置滤波会重新等待；普通急停只清控制器状态，AHRS 继续运行且历史保留。

云台每个 200 Hz 周期依次处理 CAN 命令转发、遥控器底盘命令发送、姿态状态发送、发射机构控制。`app_sentry_gimbal_chassis_tx_200hz()` 负责遥控速度和急停。仅在 CAN 模式且云台就绪时，`app_gimbal_comm_process()` 才基于最近 100 ms 内的 `0x120` 计算并发送 `0x111`。控制源切换时 `app_gimbal_comm_reset_radar()` 丢弃待处理的速度和斜坡状态。

### 2.4 遥控输入

[drv_dbus.h](../Self_core/Drv/Drv_dbus/drv_dbus.h) 可以直接把摇杆、滚轮、拨杆绑定到用户变量，示例见[使用文档第 6 节](USAGE.md#6-遥控器绑定)。

| 接口 | 用法 |
| --- | --- |
| `DRV_DBUS_UPDATE(table)` | 取帧并更新绑定数组，各行填 `{RC_CH0, &cmd.speed, 3.0f}`。返回状态须与 `DRV_DBUS_VALID` 比较。传指针时改用 `drv_dbus_port_apply(table, count)`。 |
| `DRV_DBUS_APPLY(rc, table)` | 按已有快照更新数组，方便同时读取其他量。传指针时用 `drv_dbus_apply(rc, table, count)`。传入 NULL 帧会清零表内目标。 |
| `drv_dbus_value(rc, input)` | 返回 −1～1。拨杆上、中、下输出 +1、0、−1。 |
| `drv_dbus_select(rc, input, up, middle, down)` | 按上、中、下挡选值，模拟量以半行程分挡。C11 下全整数或枚举返回 `int32_t`，任一值为浮点数时自动调用 `drv_dbus_selectf` 返回 `float`。无输入返回零。 |
| `drv_dbus_read_axis(rc, input, deadzone, cut_only, &value)` | 死区 0～659 个原始计数，默认将剩余行程重新铺满。传入 true 保留死区外斜率。返回值表示是否读到本次输入。 |

现有车型通过 [app_input.h](../Self_core/App/common/input/app_input.h) 的 `app_remote_update()` 在 1 kHz 调度中使用一份快照。`app_remote_get()` 取本周期指令，`online` 表示收到完整帧，`source` 决定控制来源。`app_remote_axis_valid()` 区分已绑定轴的有效回中和未启用状态。`app_input_read_keys(APP_INPUT_SOURCE_DBUS)` 在手动模式返回 W/S/A/D 掩码。

机构新增的手动目标可每周期调用 `DRV_DBUS_APPLY(app_remote_manual_data(), controls)`。`app_remote_manual_data()` 仅在手动且在线时返回本周期的原始帧，其余情况返回 `NULL`。该指针只在本周期内使用。已经在本周期取到快照时，无需再调用 `drv_dbus_port_get_data()`。

## 3. 驱动接口

### 3.1 DJI、达妙和翎控电机

头文件：`drv_motor.h`、`drv_motor_dm_reg.h`。`drv_motor_data_t` 保存通用反馈中的命令 ID、转速、编码器角度、温度和电流。DJI 电机反馈字段按大端解析；DJI 电流帧最多有 4 个槽位。

```c
void drv_motor_solve_dji(const uint8_t *data, drv_motor_data_t *cur);
void drv_motor_reset_frame(uint8_t *frame);
void drv_motor_set_dji(uint8_t *frame, uint8_t slot, int16_t current);

uint8_t drv_motor_init_dm(drv_motor_dm_t *motor, drv_motor_dm_mode_t mode,
                          uint16_t can_id, uint16_t Master_id,
                          float p_max, float v_max, float t_max);
void drv_motor_solve_dm(const uint8_t *data, drv_motor_dm_t *cur);
uint8_t drv_motor_dm_MIT_frame_config(uint8_t *frame,
    const drv_motor_dm_config_t *config, float p_des, float v_des,
    float t_ff, float kp, float kd);
uint8_t drv_motor_dm_position_velocity_frame_config(uint8_t *frame,
    const drv_motor_dm_config_t *config, float p_des, float v_des);
uint8_t drv_motor_dm_velocity_frame_config(uint8_t *frame,
    const drv_motor_dm_config_t *config, float v_des);
uint8_t drv_motor_dm_PVT_frame_config(uint8_t *frame,
    const drv_motor_dm_config_t *config, float p_des,
    uint16_t v_des, uint16_t i_des);
uint8_t drv_motor_dm_command_frame(uint8_t *frame, drv_motor_dm_cmd_t command);
uint8_t drv_motor_dm_read_reg_frame_config(uint8_t *frame, uint16_t cmd_id,
    const drv_motor_dm_reg_t reg);
uint8_t drv_motor_dm_read_reg_response_parse(drv_motor_dm_reg_info_t *reg_info,
    const uint8_t *data, uint8_t len);
uint8_t drv_motor_dm_write_reg_frame_config(uint8_t *frame, uint16_t cmd_id,
    const drv_motor_dm_reg_t reg, drv_motor_dm_w_reg_value_t value);
uint8_t drv_motor_dm_write_reg_response_parse(drv_motor_dm_reg_info_t *reg_info,
    const uint8_t *data, uint8_t len);
uint8_t drv_motor_dm_save_params_frame_config(uint8_t *frame, uint16_t cmd_id);
uint8_t drv_motor_dm_save_params_response_parse(uint16_t cmd_id,
    const uint8_t *data, uint8_t len);
```

达妙配置中的位置、速度、扭矩范围单位分别是 rad、rad/s、N·m。初始化和帧构建函数返回 `1` 表示成功、`0` 表示参数无效；初始化只保存本地配置，不会发送命令或使能电机。模式和错误状态使用 `drv_motor_dm_mode_t`、`drv_motor_dm_err_status_t`。寄存器读写、回复解析和参数保存接口及寄存器枚举见对应头文件。翎控函数目前属于未完整适配接口，使用前需自行核对硬件协议。

达妙寄存器请求和回复解析函数只组帧或检查接收到的数据，不负责发 CAN 或等待回复。保存参数命令会写入电机 Flash；仅在明确需要时调用，避免在周期任务里重复保存。

### 3.2 IMU

头文件：`drv_imu.h`。`drv_imu_t` 保存原始与物理量传感器数据、四元数、欧拉角和滤波状态。加速度单位为 g，角速度单位为 rad/s，欧拉角单位为度。

```c
void drv_imu_init(drv_imu_t *imu, const drv_imu_bus_t *bus);
void drv_imu_start(drv_imu_t *imu);
void drv_imu_set_euler_mode(drv_imu_t *imu, drv_imu_euler_mode_t mode);
uint8_t drv_imu_set_mounting(drv_imu_t *imu, float roll_deg, float pitch_deg, float yaw_deg);
void drv_imu_get_body_quat(const drv_imu_t *imu, drv_imu_quat_t *out);
void drv_imu_get_body_gyro(const drv_imu_t *imu, drv_imu_real_t *out);
void drv_imu_get_body_acc(const drv_imu_t *imu, drv_imu_real_t *out);
uint8_t drv_imu_set_algorithm(drv_imu_t *imu, drv_imu_algorithm_t algorithm);
void drv_imu_reset_filter(drv_imu_t *imu);
void drv_imu_read_acc_raw(drv_imu_t *imu);
void drv_imu_read_gyro_raw(drv_imu_t *imu);
void drv_imu_data_convert(drv_imu_t *imu);
void drv_imu_read_temp(drv_imu_t *imu);
void drv_imu_update(drv_imu_t *imu, float dt);
void drv_imu_mahony_update(drv_imu_t *imu, float dt);
void drv_imu_ekf_update(drv_imu_t *imu, float dt);
void drv_imu_vqf_update(drv_imu_t *imu, float dt);
void drv_imu_ekf_default_config(drv_imu_ekf_config_t *config);
void drv_imu_vqf_default_config(drv_imu_vqf_config_t *config);
uint8_t drv_imu_ekf_configure(drv_imu_t *imu, const drv_imu_ekf_config_t *config);
uint8_t drv_imu_vqf_configure(drv_imu_t *imu, const drv_imu_vqf_config_t *config);
void drv_imu_quat_to_euler(drv_imu_t *imu);
void drv_imu_calibrate_gyro(drv_imu_t *imu, uint16_t sample_count);
void drv_imu_initial_alignment(drv_imu_t *imu);
void drv_imu_calibrate_pose(drv_imu_t *imu);
void drv_imu_restart(drv_imu_t *imu);

/* BMI088/SPI1 硬件适配接口 */
void drv_imu_port_init(drv_imu_t *imu);
uint8_t drv_imu_port_async_start(void);
uint8_t drv_imu_port_snapshot_update(drv_imu_t *imu);
uint8_t drv_imu_port_is_online(uint32_t timeout_ms);
uint32_t drv_imu_port_get_busy_count(void);
uint32_t drv_imu_port_get_error_count(void);
```

端口采样分为异步启动和快照复制；`snapshot_update()` 返回 `1` 表示拿到了新的一组完整采样。在线状态由最近一次完整快照的时间决定。

姿态解算使用 `drv_imu_update()`，按 `imu->algorithm` 分发至 Mahony、EKF 或 VQF。初始化默认使用 Mahony；云台启动时读取 `Config/algorithm_cfg.h` 的 `IMU_AHRS_ALGORITHM`。三个专用 `*_update()` 入口会自动切换算法。`dt` 为两次有效采样之间的秒数，有效范围为 `(0, 0.1]`；非有限或越界周期、非有限陀螺数据会跳过更新，加速度为零或非有限时仍进行陀螺积分。更新不读取硬件、不换算原始数据、不转换欧拉角。

滤波器四元数为标量在前的传感器系到世界系旋转；传感器水平放置时，静止加速度读数沿其 `+Z`，竖装时该方向会落在其他传感器轴上。全部算法先扣除 `gyro_offset`、`acc_offset`；EKF/VQF 在线估计额外的残余陀螺零偏，单位 rad/s，保存在 `imu->filter.ekf.bias` / `imu->filter.vqf.bias`，不修改原始角速度或静态标定值。六轴传感器无法提供绝对航向；运动中绕重力方向的零偏不可观，yaw 仍可能长期漂移。

`imu->quat` 始终是传感器系姿态，供 Mahony/EKF/VQF 在原传感器坐标中融合。`mounting_quat` 保存传感器系到等效水平机体系的固定安装旋转，驱动初始化默认单位四元数。`drv_imu_set_mounting()` 以度接收 ZYX 安装角，`q_mount = qz(yaw) * qy(pitch) * qx(roll)`；非有限参数返回 `0` 且不修改实例，设置安装角不重置滤波器。`drv_imu_get_body_quat()` 返回 `q_body = imu->quat * conjugate(q_mount)`；`drv_imu_quat_to_euler()` 先计算同一补偿四元数，再按所选模式更新 `imu->euler`，不会将补偿写回滤波器姿态。应在 AHRS 更新上下文或暂停更新时设置安装角。

哨兵云台在自身初始化中调用 `drv_imu_set_mounting(imu, 0.0f, -90.0f, 0.0f)`，其他车型分别设置各自实例的机械安装方向；当前实机配置为 `0/-90/0`，补偿后车体水平时 `imu->euler.roll/pitch` 应接近 `0°`，传感器四元数仍包含真实安装角。固定补偿不把上电时的任意倾斜当成水平。`drv_imu_get_body_gyro()` 先在传感器系扣除 `gyro_offset`，再减去 EKF/VQF 的在线 `bias` 或加上 Mahony 的 `integral_fb`，最后旋转到同一机体系，单位仍为 rad/s；不改写原始数据和滤波状态。当前安装方向下 yaw 角速度主要来自传感器 x 轴。云台 `0x122` yaw 角速度反馈取该结果的 z 分量并低通。

VQF 的五组低通用 `filter.vqf.lp_initialized[5]` 显式区分启动平均与二阶历史就绪，`init_time[5]` 保存累计启动时间。复位清零历史和标记，算法不再生成 `NaN` 哨兵。这样避免在 Keil ARMclang 默认浮点模式中依赖特殊浮点值，同时保留作者算法的启动过程、时间常数和零偏估计公式。参见 [Arm 对浮点模式与 NaN 的说明](https://documentation-service.arm.com/static/671fa191ad463325b23263ce#page=63)。

| 算法 | 实现与默认参数 | 调试状态 |
| --- | --- | --- |
| `DRV_IMU_ALGO_MAHONY` | 原有重力方向 PI 反馈。 | `integral_fb` |
| `DRV_IMU_ALGO_EKF` | 右乘四元数误差状态 EKF；状态为三维姿态误差和三维陀螺零偏；解析旋转积分、`F P Fᵀ + Q` 预测、重力量测及 Joseph 协方差更新。默认陀螺噪声密度 `0.015 rad/s/√Hz`、零偏随机游走 `0.0001 rad/s/√s`、归一化重力噪声 `0.035`、加速度模长偏离门限 `0.2g`、创新距离平方门限 `11.345`。 | `filter.ekf.covariance`、`acc_used`、`innovation_squared`、`bias` |
| `DRV_IMU_ALGO_VQF` | 作者在线 VQF 的六轴 C 移植，保留惯性系二阶 Butterworth 加速度滤波、倾角修正、运动/静止零偏估计。默认 `tau_acc=3s`、静止检测滤波 `0.5s`、静止持续 `1.5s`、角速度偏差 `2deg/s`、加速度偏差 `0.5m/s²`；两种零偏估计均开启。 | `filter.vqf.rest_detected`、`rest_deviation`、`bias` |

`*_default_config()` 填充默认参数。`*_configure()` 先校验再应用，成功返回 `1`，无效配置返回 `0` 且不修改实例；传 `NULL` 恢复默认参数。EKF 噪声参数均为标准差。VQF 的静止加速度门限使用 **m/s²**，驱动内部将 g 转为 m/s² 后处理；角速度相关配置沿用上游 **deg/s** 单位。VQF 在 `dt` 改变时更新系数并转换滤波历史，初始化平均时间按实际有效采样时间累计；其低通系数及历史采用 double，避免 1 kHz、低截止频率时的精度损失。具体字段及单位见 `drv_imu.h`。

算法切换会保留当前四元数并清除所选算法历史；重复选择同一算法不会重置。`drv_imu_reset_filter()`、重标定陀螺零偏、初始重力对准都会重置在线零偏和协方差；配置和静态零偏仍保留。`drv_imu_initial_alignment()` 以当前加速度建立倾角并令初始 yaw 为零，建议在启动 EKF 前完成，以免较大的初始姿态误差被创新门限拒绝。`filter` 是联合体，只能读取当前算法对应成员。配置、切换、对准及重置应在同一 AHRS 执行上下文中调用，或暂停更新后调用。

代码来源及完整 MIT 许可见 `Self_core/Drv/Drv_imu/VQF_LICENSE.txt`，上游为 [dlaidig/vqf](https://github.com/dlaidig/vqf)，EKF 误差定义参考 [Solà 的误差状态卡尔曼滤波推导](https://arxiv.org/abs/1711.02508)。

### 3.3 DBUS、VOFA、裁判系统与功率计

| 模块 | 主要接口 | 说明 |
| --- | --- | --- |
| DBUS (`drv_dbus.h`) | `drv_dbus_decode()`、`drv_dbus_port_init()`、`drv_dbus_port_read_snapshot()`、`drv_dbus_port_get_data()` | USART3 DMA + IDLE 接收 18 字节 DBUS 帧，解码保留原始值，按绑定读取输入。 |
| VOFA (`drv_vofa.h`) | `drv_vofa_pack(data, frame)`、`drv_vofa_port_init()`、`drv_vofa_port_send(data)` | 8 个 `float` 打包为 JustFloat 帧；通过 USART1 非阻塞发送。 |
| 裁判系统 (`drv_referee.h`) | `drv_referee_init()`、`drv_referee_process(data, len)`、`drv_referee_get_data()`、`drv_referee_port_init()`、`drv_referee_port_process()` | 解析增量字节流、检查 CRC 并提供最新数据快照；端口运行在 USART6。 |
| 功率计 (`drv_power_measure.h`) | `drv_power_solve(can_data, data)`、`drv_power_port_can_init(hcan, rx_cb)` | 解析 8 字节 CAN 数据；电压和电流以 0.01 V、0.01 A 为单位，`power` 为 W。 |

`drv_dbus_port_read_snapshot(&data, &age_ms)` 原子读取最近一帧和距最近接收事件的毫秒数。仅 `DRV_DBUS_VALID` 返回帧数据，等待首帧、接收错误或超时时数据清零。`drv_dbus_port_get_data()` 返回只读原始帧或 `NULL`，静态快照在下次调用时更新。

VOFA 定义：`DRV_VOFA_CHANNEL_COUNT == 8`，`DRV_VOFA_FRAME_SIZE == 36`。帧内容是 8 个 IEEE-754 `float` 的原始小端字节，后接 `00 00 80 7F`。发送状态为 `DRV_VOFA_OK`、`DRV_VOFA_ERR_BUSY`、`DRV_VOFA_ERR_ARGUMENT` 或 `DRV_VOFA_ERR_UART`。端口持有发送缓冲区；调用方只需提供至少 8 个 `float`。

`drv_referee_get_data()` 返回模块持有的只读快照；不要在调用方释放或改写。`drv_referee_get_and_clear_flags()` 返回并清除更新标志，标志定义为 `REFEREE_FLAG_*`。

裁判系统常规链路已按 **RoboMaster 2027 V1.0.0（20261029）** 对齐。固定长度命令仅接受精确的数据段长度，旧版本数据不混用；已移除协议中不存在的 `0x0205`。血量中的前哨按 `outpost_R_hp`、`outpost_B_hp` 表示开局红/蓝侧前哨，`damage_difference` 为有符号伤害差；位置结构的重装坐标为 `heavyengineer_x/y`，原工程坐标为保留位。`robot_status.bullet_speed_limit` 为弹速上限，供电状态位位于数据偏移16；`buff` 不再包含剩余能量。伤害包新增命中序号与装甲检测面坐标（mm）。事件、RFID、雷达标记等原始状态位按2027版对应表解释。

`0x0301` 接收校验开放子命令及实际内容长度，保存到 `interaction`，有效内容字节数为 `interaction_data_length`，更新标志为 `REFEREE_FLAG_INTERACTION`；只保留最新一包，不在驱动中执行命令。发送仍使用 `drv_referee_port_send(CMD_ROBOT_INTERACTION, &packet, 6 + content_length)`，不要对短内容直接传整个 `sizeof(packet)`。图形/字符格式沿用原接口，雷达子命令 `0x0121` 已扩展至13字节，哨兵/雷达自主决策指令接收方为 `REFEREE_SERVER_ID`（`0x8080`）。内容最多112字节，整个 `0x0301` 上行最高30Hz；调用方负责发送者/接收者权限和限频，接收额度还受基地损失血量对应的后勤系数影响。小地图、图传自定义数据及雷达无线链路暂未实现。

### 3.4 指示灯、蜂鸣器和乐谱

- `drv_led.h`：`drv_led_port_init()` 初始化板载 RGB LED；`drv_led_set(color, state)`、`drv_led_toggle(color)` 和 `drv_led_rgb(r, g, b)` 控制颜色。核心层也可通过 `drv_led_init()` 注入 GPIO 回调。
- `drv_buzzer.h`：`drv_buzzer_port_init()` 绑定蜂鸣器 PWM；`drv_buzzer_on/off/toggle()` 控制输出，`drv_buzzer_set_freq(freq_hz)` 和 `drv_buzzer_set_duty(duty)` 更新音调及占空比。
- `drv_melody.h`：`drv_melody_play(notes, loop)` 播放以 `{0, 0}` 结尾的音符数组；需周期调用 `drv_melody_update()` 推进播放状态。此模块标注为未测试。

### 3.5 IST8310 磁力计

磁力计在 `Self_core/Drv/Drv_mag` 内保留两组文件：`drv_mag.h/.c` 是只依赖标准 C 的 IST8310 寄存器核心；`drv_mag_port.h/.c` 负责 C 板 I2C3、复位、DRDY、采样状态机、错误重试和快照。APP 只调用端口初始化、后台处理和读快照接口，不持有总线配置或设备实例。

| 接口 | 行为 |
| --- | --- |
| `IST8310_Init(dev, config)` | 外部完成硬件复位及等待后调用；检查 ID=`0x10`，写配置并逐项回读校验，成功才置 `initialized`；不启动转换。 |
| `IST8310_StartMeasurement(dev)` | 触发一次转换。16 次平均配置下，两次触发至少间隔 6 ms，由端口内部状态机调度。 |
| `IST8310_Read(dev, data)` | 先检查 STAT1 就绪，再连续读取三轴及 STAT2；仅在完整读取成功时修改输出；返回 `IST8310_NOT_READY` 时继续等待。 |
| `IST8310_SoftReset(dev)` | 发软复位并使初始化失效；调用方等待后重新初始化。 |
| `IST8310_SelfTest(dev, result)` | 独立的阻塞式极性诊断；先暂停常规采样，禁止在 ISR 调用。诊断期间关闭温度补偿，退出时恢复普通模式；零轴返回结果不确定，恢复失败使实例失效。正常启动不自动运行该诊断。 |
| `drv_mag_port_init()` | APP 启动入口：绑定 EXTI3 并开始复位状态机，随后检查芯片和配置 I2C3 上的磁力计；EXTI 冲突返回 `IST8310_ERR_BUSY`。仅云台板调用。 |
| `drv_mag_port_process()` | 云台 1 kHz 控制回调每周期调用；仅推进状态机并发起中断式 I2C 事务，不等待总线完成。I2C 完成后由后续周期处理结果。 |
| `drv_mag_port_read_snapshot(out)` | APP 读取一致快照，可在中断读取；返回 `false` 表示未启用或空指针。返回 `true` 后仍须检查 `valid` 和 `online`。 |

`IST8310_Status_t` 区分参数、未初始化、总线忙、I/O、超时、芯片 ID 和配置校验错误。BSP 不再丢弃 HAL 状态，端口把它转换为驱动错误。失败读取不会更新样本或计数。采样、超时和健康状态均属于设备驱动职责；APP 层仅保留板型选择和调度。

快照中 `sample.raw` 为有符号三轴原始计数，`x_uT/y_uT/z_uT/norm_uT` 为传感器坐标系未标定磁场，单位 µT；`stat1/stat2/overrun/field_interrupt` 保留硬件状态。`sample_count`、`last_update_ms` 仅在成功采样时更新；`valid` 表示曾有完整数据，`online` 还要求当前采样正常且数据年龄小于 100 ms。失败后保留旧数据供诊断，500 ms 后复位重试；`error_count/recovery_count/last_error` 保留历史，恢复后 `last_error` 不清零。毫秒时间戳使用无符号差值处理回绕。

读快照与发布直接使用 CMSIS 的 `__get_PRIMASK()`、`__disable_irq()` 和 `__set_PRIMASK()` 保存、屏蔽并恢复中断状态，I2C 事务通过中断异步执行，不阻塞控制回调。磁力计 DRDY 中断记录数据就绪时间戳；采样值更新时保留该时间，便于和 1 kHz IMU 样本按时间对齐。磁力计 16 次平均转换周期至少 6 ms，因此控制周期之间会沿用最近一次有效磁场样本，不会每毫秒产生新磁场值。自检与低噪声采样时序依据 [iSentek IST8310 数据手册 1.5，第 3.1 节](https://www.rotorama.com/cms/assets/docs/c3d038dac08756c9d93c76d8eed6b1bb/32690-1/ist8310datasheet-3dmagneticsensors.pdf)。

磁场数据尚未参与 Mahony/EKF/VQF 姿态融合，不能直接当作航向角使用；软硬铁标定和磁力计到 IMU 的坐标变换需要单独确定。现有控制及 CAN 姿态仍使用同一组六轴融合结果与编码器补偿。

## 4. 数学、滤波与 PID

### 4.1 数学（`lib_math.h`）

| 函数 | 用途 |
| --- | --- |
| `lib_clamp(value, min, max)`、`lib_remap_clamp(...)` | 限幅、区间线性映射。 |
| `lib_get_shortest_path(target, measure)`、`lib_rad_norm(rad)` | 角度最短差和弧度归一化，单位 rad。 |
| `lib_deg_to_rad(deg)`、`lib_rad_to_deg(rad)` | 度与弧度转换。 |
| `lib_rpm_to_rad_s(rpm)`、`lib_rad_s_to_rpm(rad_s)` | RPM 与 rad/s 转换。 |
| `lib_motor_rpm_to_mm_s(...)`、`lib_motor_mm_s_to_rpm(...)` | 电机转速与轮缘线速度转换，半径单位 mm。 |
| `lib_enc13_relative_rad(raw_enc, zero_enc)`、`lib_enc_conv(value, dir)` | 13 位编码器相对角和 13/16 位计数换算。 |
| `lib_encode_symmetric(...)`、`lib_encode_unsigned(...)` | 将有符号或非负浮点范围映射到 `uint16_t` 编码。 |
| `lib_fast_sigmoid(x)` | 快速 Sigmoid 近似。 |

编码器转换方向常量为 `LIB_ENC13_TO_RAD`、`LIB_RAD_TO_ENC13`、`LIB_ENC16_TO_RAD`、`LIB_RAD_TO_ENC16`。

### 4.2 滤波（`lib_filter.h`）

```c
void lib_lpf_init(lib_lpf_t *lpf, float cutoff_hz);
float lib_lpf_update(lib_lpf_t *lpf, float input, float dt);
void lib_swf_init(lib_swf_t *swf, float *buf, uint16_t len);
float lib_swf_update(lib_swf_t *swf, float input);
```

低通滤波 `dt` 以秒为单位且必须大于 0；滑动窗口缓冲区由调用方提供，长度至少为 `len`。

### 4.3 PID（`lib_pid.h`）

所有计算接口显式接收周期 `dt`（秒）。每个控制环应持有独立的 `lib_pid_t` 状态，输出限幅、积分限幅和前馈参数由 `lib_pid_init()` 配置。

```c
void lib_pid_init(lib_pid_t *pid, float kp, float ki, float kd,
    float kff_g, float kff_y, float max_ff_g, float max_ff_y,
    float min_out, float max_out, float max_iout);
void lib_pid_reset(lib_pid_t *pid);
float lib_pid_calc(lib_pid_t *pid, float target, float measure, float dt);
float lib_pid_ff_calc(lib_pid_t *pid, float target, float measure,
    float ff_g, float ff_y, float dt);
float lib_pid_pos_calc(lib_pid_t *pid, float target, float measure,
    float ff_g, float ff_y, float speed, float dt);
void lib_pid_set_2dof_weight(lib_pid_t *pid, float weight_p, float weight_d);
float lib_pid_deriv_first_calc(lib_pid_t *pid, float target, float measure,
    float dt);
float lib_pid_2dof_calc(lib_pid_t *pid, float target, float measure, float dt);
```

模糊 PID 使用 `lib_pid_fuzzy_t`，由 `lib_pid_fuzzy_init()` 初始化，`lib_pid_fuzzy_cfg()` 配置量化因子，可用 `lib_pid_fuzzy_load_default_rules()` 加载默认规则，最后以 `lib_pid_fuzzy_calc(pid, target, measure, dt)` 计算。

## 5. BSP 常用接口

应用代码通常不直接调用 BSP；下列接口主要供 DRV 的硬件适配层使用。句柄类型由 `bsp_cfg.h` 导入。

| 头文件 | API |
| --- | --- |
| `bsp_can.h` | `bsp_can_start(hcan, filter_bank, slave_filter_bank)`、`bsp_can_tx(hcan, std_id, data[8])`、`bsp_can_rx_reg(hcan, std_id, callback)`、`bsp_can_rx_irq_handler(hcan)` |
| `bsp_uart.h` | `bsp_uart_tx(huart, data, len)`、`bsp_uart_rx_dma(huart, data, len)`、`bsp_uart_reg_tx_cplt_callback(huart, callback)`、`bsp_uart_reg_rx_idle_callback(huart, callback)`、`bsp_uart_irq_handler(huart)` |
| `bsp_tim.h` | `bsp_tim_pwm_start/stop(htim, channel)`、`bsp_tim_pwm_set_freq(htim, channel, freq_hz)`、`bsp_tim_pwm_set_compare(htim, channel, compare)`、`bsp_tim_reg_callback(htim, callback)`、`bsp_tim_get_tick_ms()`、`bsp_tim_delay_ms(ms)` |
| `bsp_spi.h` | `bsp_spi_transceive(hspi, tx, rx, size)`、`bsp_spi_transceive_dma(hspi, tx, rx, size)`、`bsp_spi_reg_dma_callbacks(hspi, complete, error)`、`bsp_spi_abort_dma(hspi)` |
| `bsp_i2c.h` | 同步和异步传输分别调用 `bsp_i2c_transfer(&transfer)`、`bsp_i2c_transfer_async(&transfer)`，均由 `transfer.direction` 选择 `BSP_I2C_READ` 或 `BSP_I2C_WRITE`。设备句柄、地址、寄存器、数据缓冲区、长度和超时统一放在 `bsp_i2c_transfer_t`；超时仅用于同步传输。异步状态通过注册的完成回调报告。 |
| `bsp_gpio.h` | `bsp_gpio_exti_register(pin, callback, context)` 注册单根 EXTI 线；`0` 成功，`1` 参数无效或占用冲突，传 `NULL` 回调注销。HAL EXTI 回调由 BSP 统一分发。 |

`bsp_uart_irq_handler()` 只分发 IDLE 回调，不调用 `HAL_UART_IRQHandler()`。USART1/3/6 在 IRQ 的 USER CODE 区调用 BSP，返回后由 CubeMX 生成的代码调用一次 HAL；不要在 USER CODE 区另调 HAL 或提前 `return`。

其他板级 API 见 `bsp_adc.h`、`bsp_flash.h`、`bsp_gpio.h`、`bsp_i2c.h`。HAL 中断应通过相应 BSP/DRV 回调入口分发，不要从应用逻辑绕过驱动直接操作 HAL 状态。

`bsp_can_tx()` 固定发送 8 字节标准数据帧。CAN1 使用 16 项非阻塞软件缓冲，发送完成中断继续向空闲硬件邮箱提交；同一 ID 尚未提交的数据会被新值替换，避免积压旧速度/姿态。CAN2 仍直接提交硬件邮箱。返回 `0` 表示已接受，`1` 表示参数无效、CAN1 缓冲满或 CAN2 提交失败；不保证获得总线 ACK。

`drv_imu_get_body_acc()` 使用同一个安装四元数旋转原始加速度到机体系，单位 g、包含重力，不修改驱动的传感器采样。
