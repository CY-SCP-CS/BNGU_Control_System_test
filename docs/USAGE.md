# BNGU Control System 使用文档

本文面向首次编译、配置和运行本项目的开发者。代码接口和 CAN 数据结构见 [API 参考](API_Reference.md)。

## 1. 项目组成

固件运行在 STM32F407 上。`Core` 和 `Drivers` 提供 CubeMX/HAL 基础；`Self_core/Bsp` 封装板级外设，`Self_core/Drv` 实现传感器、电机和协议驱动，`Self_core/App` 运行底盘、云台和系统控制，`Self_core/Lib` 提供通用算法。

编译前在 CMake 或 Keil 选择车组和板型，详见[目标对照表和配置文件说明](../cmake/README.md)。`Self_core/project_cfg.h` 统一引入配置，构建必须提供 `CURRENT_BOARD` 和 `CURRENT_ROBOT`。

## 2. 编译

### 工具

- CMake 3.22 或更新版本。
- Ninja。
- GNU Arm Embedded 工具链，命令行可找到 `arm-none-eabi-gcc`。
- Windows 可使用已安装的 STM32CubeCLT；也可使用工程附带的 MDK-ARM 工程。

### CMake 构建

以下以哨兵云台为例，从仓库根目录运行。

```powershell
cmake --preset SENTRY_Gimbal_Debug
cmake --build --preset SENTRY_Gimbal_Debug --parallel 4
```

构建同一目标的 Release 固件。

```powershell
cmake --preset SENTRY_Gimbal_Release
cmake --build --preset SENTRY_Gimbal_Release --parallel 4
```

生成目录分别为 `build/SENTRY_Gimbal_Debug` 和 `build/SENTRY_Gimbal_Release`，固件文件为 `BNGU_Control_System.elf`。若 CMake 找不到 ARM 编译器，先将工具链的 `bin` 目录加入 `PATH`，再清除对应构建目录中的 CMake 缓存并重新配置。不要复用为另一个板型配置过的旧构建目录。

### CubeMX 重新生成代码

打开 `BNGU_Control_System.ioc` 后，保留 `Keep User Code when re-generating`，并确认栈大小为 `0x1000`（4 KiB）。栈大小应在 CubeMX 配置中设置，以便生成后的 Keil 启动文件和 CMake 链接脚本保持一致。

Keil 工程中，CubeMX 生成的源文件统一放在 `Application/User/Core`、`Drivers/STM32F4xx_HAL_Driver` 和 `Drivers/CMSIS` 分组；`05_Core` 只保留头文件，`06_Startup` 保留启动汇编。`Self_core` 的应用和驱动保留在原有自定义分组中。不要把同一个 Core 或 HAL 源文件再次添加到其他分组，否则会产生大量 `L6200E: Symbol ... multiply defined` 链接错误。

当前 `.ioc` 选择 `MDK-ARM V5.32`；需要更新 CMake 工程时，在 Project Manager 中切换到 CMake 后生成。生成完成后在 Keil 中重新加载工程并执行 `Rebuild all target files`，确保使用新的源文件列表。

新增 `Self_core` 源文件时同步维护根目录 `CMakeLists.txt` 和 `MDK-ARM/BNGU_Control_System.uvprojx`；当前两者均包含装甲车的关节和麦轮控制源文件。`Core/Src/syscalls.c`、`sysmem.c` 为 GCC 运行库适配，仅由 CMake 使用，无须加入 Keil。

### 烧录

可在 MDK-ARM 工程中构建并通过已配置的调试器下载，也可将对应 `.elf` 交给本机 STM32 烧录工具。请确认下载目标是正在调试的板型，并使用该板型刚生成的固件。

## 3. 上电与启动

启动顺序由 `Core/Src/main.c` 管理：HAL 和时钟初始化，初始化 CubeMX 外设，调用 `app_init()` 注册驱动及控制回调，再启动 TIM14 更新中断。主循环持续调用 `app_control_process()`。

TIM14 的控制周期为 1 ms。接入 DBUS 的板型每周期先刷新一次遥控映射，各机构共享本次结果。哨兵云台随后更新 IMU AHRS 并运行 yaw/pitch 控制，每 5 个周期处理一次 CAN 命令转发、底盘速度发送和发射机构控制（200 Hz）。哨兵底盘的控制入口为 1 kHz。裁判系统接收数据在底盘板的主循环处理。

云台板上电时会校准陀螺仪零偏并建立初始姿态。校准期间保持云台和 IMU 静止；上电后若姿态跳动或零点不稳定，先检查安装牢固度和校准时的振动。

零偏标定结束后才开始运行所选姿态算法。当前 VQF 的启动平均需要约 3 s 新 IMU 样本建立内部低通历史；期间继续解算和发送姿态，但电机保持零输出，历史就绪后再进入下面的反馈等待和目标对齐。该阶段跟随算法实际状态，不是固定延时；普通急停不会重置 AHRS，因此滤波历史已建立时退出急停只需约 20 ms 的反馈等待。重新复位芯片、重置滤波或切换到 VQF 后需要重新建立历史。可在 Watch 查看 `app_gimbal_imu.filter.vqf.lp_initialized` 和 `init_time`；就绪由 `drv_imu_filter_is_ready()` 统一判断，App 不直接读取算法内部数组。

哨兵云台在开机、急停退出或反馈超时恢复时，先等待大 yaw、小 yaw、pitch 三个电机的合法首帧，以及新 IMU 采样完成融合。反馈均未超过 20 ms 且连续有效 20 ms 后，首个就绪周期只把 yaw/pitch 目标对齐到当前实际姿态并保持零输出，下一周期再进入控制。不会把编码器尚未收到首帧时的默认值 `0` 当成真实角度，也不会在启动时强制把 pitch 拉到水平。任一云台电机或 IMU 反馈达到 20 ms 未更新时停止本板电机输出、清空 PID 和速度滤波状态；恢复后重新等待和对齐，不沿用失联前的目标和发射状态。参数为 `SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS`、`SENTRY_GIMBAL_STARTUP_WAIT_MS`。

### 上位机角度与发射

哨兵云台在 CAN 模式下启用最低优先级自动巡扫：yaw 持续向左转，当前配置的目标角速度为 20°/s；pitch 从当前实际角度开始先抬头，再以 6°/s 往复。默认对地范围为 −35°～25°，同时受平台倾角换算后的关节范围约束，到当前可达边界后反向。上电或重新进入 CAN 模式时，反馈就绪后从当前姿态开始巡扫；遥控模式和急停模式不巡扫。

收到合法的 `0x121/0x123/0x125/0x127` 后，立即停止推进巡扫目标并执行小电脑命令；连续 200 ms 未处理到新的合法姿态命令时，从当前实际姿态重新开始巡扫。`0x120` 底盘命令和 `0x129` 发射命令不刷新该超时，短帧、NaN、Inf 不接管也不延长接管时间。姿态命令在 1 kHz 控制中处理，接管和恢复有最多约一个控制周期的调度延迟。参数集中在 `app_sentry_common.h` 的 `SENTRY_GIMBAL_SCAN_*` 和 `SENTRY_GIMBAL_CAN_POSE_TIMEOUT_MS`。

巡扫只生成姿态目标，不触发发射，也不清除原有发射状态；发射仍遵守下述 `0x129` 和控制源切换规则。

哨兵 pitch 的对地目标范围由 `SENTRY_GIMBAL_PITCH_MIN/MAX` 设置；编码器相对机械零位的关节范围单独由 `SENTRY_GIMBAL_PITCH_JOINT_MIN/MAX` 设置，当前同为 −35°～25°。控制器根据平台倾角把关节范围换算成当前可达的对地目标，在关节边界前 5° 逐渐削减向外电流；达到或超出边界时禁止继续向外驱动，允许向内恢复。PID、重力补偿及 CAN 姿态反馈仍使用原有的融合加编码器补偿后的对地姿态。机械零位和关节上下限应按实机标定。

默认映射下，S2 置中挡进入 CAN 控制后，`0x123` 设置绝对 yaw/pitch 而不改变发射状态；`0x127` 设置角度并请求启动摩擦轮、拨弹轮（受 `0x129` 优先级约束）。DLC=8，前后各 4 字节为小端序 `float`，单位 rad。两者切换时采用最后一帧有效角度。角度发射不等待瞄准到位。

停止时发送 `0x129`，DLC=4，数据为 `00 00 00 00`。该命令接管本次 CAN 模式的发射控制，后续角度帧继续瞄准但不会重新开火；重新发射需发送 `FF 00 00 00`。`FF FF 00 00` 只开摩擦轮，`00 FF 00 00` 让拨弹轮反转。

切换控制源时清除旧发射状态、待处理角度帧和缓存的底盘速度。重新进入 CAN 后等待新命令，`0x123` 只更新角度。回到手动挡后按映射的发射模式控制（默认由 S1 选择），急停挡停止输出。

### IMU 姿态算法

在 `Self_core/Config/algorithm_cfg.h` 中选择姿态算法后重新编译。当前云台默认使用 VQF，另外支持 EKF 和 Mahony：

```c
#define IMU_AHRS_ALGORITHM DRV_IMU_ALGO_EKF
/* 使用 VQF 时改为 DRV_IMU_ALGO_VQF。 */
```

云台已经通过统一入口 `drv_imu_update()` 调用所选算法。DMA 未提供新快照时会累计经过的控制周期，在下次有效快照到来时一起积分；最长积分间隔限制为 100 ms。其他应用可按以下顺序使用；`dt` 必须为两次有效采样的实际间隔（秒），不应重复融合同一组采样：

```c
drv_imu_init(&imu, &bus);
drv_imu_start(&imu);
drv_imu_calibrate_gyro(&imu, 1000); /* 保持静止，阻塞标定 */
drv_imu_read_acc_raw(&imu);
drv_imu_data_convert(&imu);
drv_imu_initial_alignment(&imu);
drv_imu_set_algorithm(&imu, DRV_IMU_ALGO_VQF);

/* 每次收到一组新采样后： */
drv_imu_data_convert(&imu);
drv_imu_update(&imu, 0.001f);      /* 例如 1 kHz 采样 */
drv_imu_quat_to_euler(&imu);
```

EKF 使用姿态误差和陀螺零偏共六维状态，异常加速度会被模长/创新门限拒绝。VQF 使用作者算法的六轴版本，包含运动与静止零偏估计；默认加速度时间常数为 3 秒，减小 `tau_acc` 会加快倾角响应，也会降低对运动加速度的抑制。所有算法的加速度输入为 g，陀螺输入为 rad/s，输出欧拉角为度。BMI088 没有磁力计，无法确定绝对航向或完全消除 yaw 长期漂移。

可在暂停更新后配置参数。配置接口返回 `1` 表示成功；无效配置返回 `0`，保留已有设置：

```c
drv_imu_vqf_config_t config;
drv_imu_vqf_default_config(&config);
config.tau_acc = 1.0f;
drv_imu_vqf_configure(&imu, &config);
/* EKF 对应 drv_imu_ekf_config_t / drv_imu_ekf_configure()。 */
```

配置当前算法会保留姿态并重置其历史；切换算法也会保留姿态。独立实例各自保存状态，无堆内存分配。CMake 和 MDK-ARM 已加入两个算法源文件；两种构建方式的栈预留均增至 4 KiB，以容纳协方差计算与中断调用。主机模拟测试执行 `python tests/imu/run_tests.py`，参考数值对照的运行方式见 `tests/imu/README.md`；实际板上仍需验证安装方向、噪声参数和 1 ms 周期内的执行耗时。

### IMU 竖装的水平零位

哨兵云台的安装方向在 `app_sentry_gimbal_init()` 中通过实例接口配置，不放入项目公共配置：

```c
drv_imu_set_mounting(imu, 0.0f, -90.0f, 0.0f);
```

接口接收以度表示的 ZYX 固定旋转，内部转换为四元数。姿态通过四元数复合消除安装旋转，角速度和加速度通过同一个旋转变换到机体系，再按需输出欧拉角；不能直接对某个欧拉角减去 90°。其他车型在各自初始化中设置自己的安装方向，驱动实例默认单位旋转。

Mahony/EKF/VQF 的内部 `imu->quat` 保留传感器姿态，不能将其直接当作补偿后的输出；需要四元数时调用 `drv_imu_get_body_quat()`。独立驱动实例默认无补偿，可调用 `drv_imu_set_mounting(&imu, 0.0f, -90.0f, 0.0f)` 配置。安装角是固定机械参数，不应在每次上电时将当前姿态自动记为水平，否则斜坡上的真实倾角也会被消除。

### 上位机 roll 偏置与 yaw 漂移的板端排查

先烧录本次构建的固件，在 Watch 查看 `app_gimbal_quat_tx_debug.build_time` 确认版本，再看 `app_gimbal_imu.euler`、`app_sentry_gimbal_debug.pose.quat` 和 `app_gimbal_quat_tx_debug.payload`。这三处分别对应驱动提供的安装补偿后欧拉角、含关节补偿的云台姿态和实际提交发送的字节，不需要另一台上位机提供源码。具体变量、协议解码和 pitch 接近 ±90° 时的欧拉角退化说明见 [CAN 协议](CAN_Protocol.md#云台姿态的统一基准)。

当前绕 Y 轴 -90° 安装时，航向的静止残余零偏主要落在传感器 x 轴。使用 VQF 时同时查看 `filter.vqf.rest_detected`、`filter.vqf.bias[0]` 和 `app_sentry_gimbal_debug.pose.yaw_rate`。前者判断是否持续静止，后两者分别是在线估计的残余零偏和补偿后的机体角速度。刚上电温度变化时二者仍可能在收敛；持续漂移需结合静止判定、实际采样周期和温度检查，六轴数据仍不提供绝对航向参考。`0x122` 的 yaw 角速度现已应用静态及在线零偏补偿，四元数滤波仍在传感器坐标中独立执行原有补偿。

VQF 低通初始化已改为显式就绪标记，避免依赖 Keil 默认浮点模式不保证支持的 NaN 哨兵；默认参数保持不变。主机测试除原有运动/零偏验证外，还覆盖竖装下静止 180 秒、CAN 打包、收敛后 yaw 变化和角速度输出；这些合成数据测试不能替代实机安装、温漂与接收端验证。

## 4. 控制板、外设与连线

以下列出当前 `BNGU_Control_System.ioc` 和固件初始化中配置的 MCU 引脚。它们是芯片管脚名；具体排针/连接器编号需以所用 PCB 原理图和线束为准。

| 外设/信号 | MCU 引脚 | 复用/方向 | 当前用途及连接说明 |
| --- | --- | --- | --- |
| CAN1_RX / CAN1_TX | PD0 / PD1 | AF9；RX / TX | CAN1 板间通信，两块控制板互连 |
| CAN2_RX / CAN2_TX | PB5 / PB6 | AF9；RX / TX | CAN2 本板电机和功率计总线 |
| SPI1_SCK / MISO / MOSI | PB3 / PB4 / PA7 | AF5 | BMI088 共用 SPI 总线 |
| IST8310 I2C3 SCL / SDA | PA8 / PC9 | AF4，开漏 | 板载磁力计，7 位地址 `0x0E`，HAL 地址 `0x1C` |
| IST8310 复位 / DRDY | PG6 / PG3 | GPIO 输出 / EXTI3 下降沿 | 复位低有效；DRDY 记录样本时间戳，I2C 在后台中断异步传输 |
| BMI088 加速度计 CS | PA4 | GPIO 输出，低有效 | 独立片选；不是硬件 NSS |
| BMI088 陀螺仪 CS | PB0 | GPIO 输出，低有效 | 独立片选；不是硬件 NSS |
| USART1_TX / RX | PA9 / PB7 | AF7；TX / RX | VOFA+ 从 PA9 发出；PB7 当前配置但此应用未用于接收 |
| USART3_TX / RX | PC10 / PC11 | AF7；TX / RX | DBUS 接收使用 PC11；PC10 已配置但当前应用不发送 |
| USART6_TX / RX | PG14 / PG9 | AF8；TX / RX | 裁判系统接收使用 PG9；PG14 已配置但当前应用不发送 |
| 蜂鸣器 PWM | PD14 | TIM4_CH3，AF2 | 蜂鸣器驱动输出；运行时由 BSP 设置 PWM 频率 |
| IMU 加热 PWM | PF6 | TIM10_CH1，AF3 | BMI088 加热器输出；TIM10 同时配置基础定时中断 |
| 板载 RGB LED | PH10 / PH11 / PH12 | GPIO 推挽输出 | 红 / 绿 / 蓝；无上下拉 |
| GPIO 外部中断输入 | PC4 / PC5 | GPIO 输入，EXTI 上升沿 | CubeMX 已配置，无上下拉；当前应用未见对应的板级事件处理回调 |
| HSE 外部晶振 | PH0 / PH1 | OSC_IN / OSC_OUT | 12 MHz 外部高速时钟输入/输出 |
| SWD 调试 | PA13 / PA14 | SWDIO / SWCLK | 下载与在线调试接口；烧录时保留 SWD 连接 |

### 串行总线与 DMA

| 外设 | 参数 | DMA 配置 | 中断优先级（抢占, 子优先级） |
| --- | --- | --- | --- |
| CAN1 / CAN2 | 两者均为 1 Mbps；正常模式；自动总线关闭开启，自动重发关闭。CAN1 使用过滤器 bank 0 起始；CAN2 从 bank 14 起始，过滤器分界为 bank 14。 | 无 | CAN1/2 TX、RX0、RX1：均为 (0, 0) |
| SPI1 | 主机、双线全双工、8 bit、模式 3（CPOL 高、第二边沿采样）、软件 NSS、MSB first、分频 16；当前时钟配置下 SCK 为 5.25 MHz。 | DMA2_Stream0 / Channel 3：RX，外设到内存；DMA2_Stream3 / Channel 3：TX，内存到外设；均为高优先级、普通模式。 | SPI1：(1, 0)；RX DMA：(1, 0)；TX DMA：(0, 0) |
| I2C3 | 400 kHz、7 位地址；IST8310 使用阻塞式寄存器读写。 | 无 | EXTI3：(0, 0) |
| USART1 | 115200 baud，8N1；VOFA+ 使用 TX。 | 当前应用不使用 DMA | USART1：(0, 0) |
| USART3 | 100000 baud，9 位字长、偶校验、1 停止位；DBUS 使用 RX。 | DMA1_Stream1 / Channel 4：RX，外设到内存，字节对齐、普通模式、低优先级。 | USART3 与 RX DMA：均为 (0, 0) |
| USART6 | 115200 baud，8N1；裁判系统使用 RX。 | DMA2_Stream1 / Channel 5：RX，外设到内存，字节对齐、普通模式、低优先级。 | USART6：(0, 0) |

USART3 的“9 位字长 + 偶校验”是 STM32 HAL 的配置写法，其中字长包含校验位，线上格式为 8 数据位 + 偶校验 + 1 停止位（8E1）。接线时使用 DBUS 信号输出接 PC11（USART3_RX），并确认遥控器接收机与控制板共地。SPI 片选分别控制 BMI088 加速度计与陀螺仪，调试时不要把两路 CS 短接。

### 定时器与时钟

| 定时器 | 配置 | 当前用途 |
| --- | --- | --- |
| TIM14 | PSC=83，ARR=999；APB1 定时器时钟 84 MHz，因此更新频率为 1 kHz。 | 主控制节拍；无外接引脚；更新中断优先级 (0, 0)。 |
| TIM4_CH3 | PWM1，PSC=0，ARR=65535。 | PD14 蜂鸣器输出；应用/BSP 设置目标频率。 |
| TIM10_CH1 | PWM1，PSC=0，ARR=2000；另启用基础定时中断。 | PF6 IMU 加热器；更新中断优先级 (0, 0)。 |

系统时钟由 12 MHz HSE 经 PLL 配置为 168 MHz；APB1 为 42 MHz、APB2 为 84 MHz。若改动时钟树、定时器分频或 CubeMX 配置，应重新核算 CAN 波特率、SPI 频率和控制周期，并同步更新本文档。当前已启用 I2C3，本配置没有启用 ADC。

连 CAN 时确认两端 CANH/CANL 对应、总线有合适终端电阻且波特率一致。项目 CAN 初始化使用标准帧；APP 板间 ID 和数据布局见 [API 参考的通信章节](API_Reference.md#21-底盘通信)。

### 板载磁力计运行与检查

DRDY 在最短转换等待期内到达时会保留到读取；I2C 忙后重试或异步读取期间收到的 DRDY，也会保留在本次样本的时间戳中。未收到 DRDY 时才使用状态轮询时刻作为时间戳。

云台板启动时，`app_init.c` 调用 `drv_mag_port_init()`；TIM14 的 1 kHz 控制回调每周期调用 `drv_mag_port_process()`，与 IMU 快照更新处于同一调度周期。状态机只发起中断式 I2C 读写，不等待总线；I2C 完成中断只记录结果，由后续 1 kHz 周期推进配置和采样。磁力计转换周期至少 6 ms，速率低于 IMU；快照保留 DRDY 时间戳，控制算法可据此判断样本新鲜度并与 IMU 样本配对，不会每毫秒生成一条磁场数据。`main.c` 负责 `MX_I2C3_Init()` 等外设初始化并调度应用，无须包含磁力计驱动头文件。底盘板不启用磁力计采样。硬件资源如下，修改接线时同步修改 CubeMX 配置和 `drv_mag_port.c`。

| 资源 | 连接与配置 |
| --- | --- |
| I2C3 | SCL=PA8、SDA=PC9，AF4 开漏，400 kHz；7 位地址 `0x0E`，仅端口层左移为 HAL 地址 `0x1C`。 |
| PG6 | RSTN，低有效；后台状态机拉低 50 ms、释放后等待 50 ms，再检查 ID 和配置。 |
| PG3 / EXTI3 | DRDY，下降沿。BSP 分发到端口，只置就绪标记，中断内不读 I2C。 |
| TIM14 1 kHz | `drv_mag_port_process()` 按状态异步推进复位、配置、转换及读取；I2C IRQ 完成回调不会执行驱动逻辑。转换至少等待 6 ms，DRDY 丢失时轮询状态位；20 ms 未就绪报错，500 ms 后复位重试。 |

需要磁场数据时，包含 `drv_mag_port.h` 并复制快照；时钟由端口内部提供：

```c
drv_mag_snapshot_t mag;
if (drv_mag_port_read_snapshot(&mag) && mag.online) {
    /* mag.sample.x_uT / y_uT / z_uT: 未标定的传感器系磁场，单位 µT。 */
}
```

消费者不要访问驱动实例或改写调试数据。调试器 Watch 可以查看 `s_magnetometer.published`（必要时指定 `drv_mag_port.c` 文件作用域）：`device_id` 应为 `0x10`；`sample_count` 持续增加；`error_count` 正常保持不变。`last_error` 保存最近一次历史故障，是否已恢复应结合 `online` 和采样计数判断。快照 API 还会按当前时间检查 100 ms 过期阈值；Watch 中的存储字段不会自行随时间过期。

磁力计缺失或错误不会阻断云台控制。磁场数据当前仅完成独立采集与健康管理，尚未接入姿态融合；控制角度和 CAN 反馈的六轴姿态来源保持一致。当前默认取消启动时自动极性自检；需要诊断时，先停止后台采样，再单独调用核心自检接口，完成后重新初始化驱动。

## 5. 哨兵双板运行

底盘板与云台板运行同一仓库的固件，但需分别选择板型、分别编译和烧录。

| 板型 | 主要职责 | CAN2 反馈 ID | 电流发送 ID |
| --- | --- | --- | --- |
| `BOARD_CHASSIS` | 双舵轮底盘、功率管理、CAN1 底盘反馈 | 右/左驱动 `0x201/0x202`，左/右转向 `0x205/0x206`，功率计 `0x212` | 驱动 `0x200`，转向 `0x1FF` |
| `BOARD_GIMBAL` | 双 yaw、pitch、摩擦轮、拨弹轮和 IMU | 左/右摩擦轮 `0x201/0x203`，拨弹轮 `0x202`，yaw/pitch `0x205/0x206/0x207` | yaw/pitch `0x1FE`，发射机构 `0x200` |

CAN1 负责底盘与云台之间的控制和状态交换；CAN2 连接本板电机和功率计。修改电机 ID、方向或机械零位时，需同时核对 `app_sentry_common.h` 中的配置与线束实际连接。

## 6. 遥控器绑定

| 你想做什么 | 从哪里改 |
| --- | --- |
| 新车直接控制速度、伸缩或其他变量 | 在自己的控制循环中用 [drv_dbus.h](../Self_core/Drv/Drv_dbus/drv_dbus.h) |
| 给现有车加一个机构 | 在机构的周期函数里用 `app_remote_manual_data()` 取本周期的手动输入 |
| 给现有动作换杆、反向或调死区 | 在 [remote_cfg.h](../Self_core/Config/remote_cfg.h) 当前板型下改一行 `BIND_AXIS` |
| 保留默认配置，再给另一台车单独配一份 | 复制[装甲车换绑示例](../Self_core/Config/armored/armored_remote_wheel.h)，按本节末尾的命令选用 |

### 新车直接绑变量

每行填**输入、变量地址、正满幅值**。只写要用的输入，不需要声明车型、登记动作或指定使能开关。

```c
#include "drv_dbus.h"

static float vx, spin, extension;
static const drv_dbus_binding_t controls[] = {
    {RC_CH0,   &vx,         3.0f},
    {RC_WHEEL, &spin,      10.0f},
    {RC_S1,    &extension,  0.4f},
};

void update_controls(void)
{
    DRV_DBUS_UPDATE(controls);
}
```

在 USART3 和 DMA 初始化后调用一次 `drv_dbus_port_init()`。现有接入 DBUS 的板型已完成初始化。每个控制周期在使用目标量前调用 `update_controls()`。

- `RC_CH0`～`RC_CH3` 和 `RC_WHEEL` 连续变化。第一行让 CH0 控制 −3～3 的速度。改成 `{RC_CH2, &vx, -3.0f}` 就能换杆并反向。
- `RC_S1` 和 `RC_S2` 上、中、下分别输出 +1、0、−1。上例中伸缩速度为 +0.4、0、−0.4。
- 目标可用 `float`、`volatile float` 或结构体成员。一根杆能控制多个量，同一目标以最后一行为准。未绑定的变量不会被写入。
- `DRV_DBUS_UPDATE` 返回状态枚举。如需判断是否收到有效帧，写 `DRV_DBUS_UPDATE(controls) == DRV_DBUS_VALID`。每周期调用一次即可。
- `DRV_DBUS_UPDATE` 和 `DRV_DBUS_APPLY` 直接传数组。封装函数时，数组形参会变成指针，请显式传长度，使用 `drv_dbus_port_apply(table, count)` 或 `drv_dbus_apply(rc, table, count)`。

### 同时控制连续量和三挡量

只取一次快照，速度、挡位和使能就来自同一帧。单个量可以直接赋值。已有绑定表也能用 `DRV_DBUS_APPLY(rc, controls)` 共享这帧。

```c
#include "drv_dbus.h"

static float spin, extension;
static int gear;
static bool enable;

void update_controls(void)
{
    const drv_dbus_data_t *rc = drv_dbus_port_get_data();
    spin      = 8.0f * drv_dbus_value(rc, RC_CH0);
    extension = drv_dbus_select(rc, RC_S1, 0.45f, 0.20f, -0.10f);
    gear      = drv_dbus_select(rc, RC_S2, 3, 1, 0);
    enable    = drv_dbus_select(rc, RC_WHEEL, true, false, false);
}
```

`drv_dbus_select` 依次填上、中、下三个值。全为整数或枚举时返回 `int32_t`，含小数时返回 `float`。摇杆和滚轮也能分挡，偏移达到 +330 或 −330 个计数时分别选上、下挡，其间为中挡。

直接绑定和 `drv_dbus_value` 默认零死区。摇杆和滚轮的中心值为 1024，范围为 364～1684。若要消除中心附近的抖动，可将上例的 `spin` 赋值换成 `drv_dbus_read_axis(rc, RC_CH0, 15, false, &spin);`，再用 `spin *= 8.0f;` 换算为实际速度。

无帧或所选输入越界时输出零，即使中挡设为了非零值。接收错误或断联达到 100 ms 时，下一次更新将绑定目标清零。

### 给现有车增加自己的变量

接入 DBUS 的车组已在 1 kHz 调度开头统一采样。将下面的函数放在机构模块中，每周期执行一次。手动以外的控制源或断联时，`app_remote_manual_data()` 返回 `NULL`，驱动会把这些手动目标清零。不要把更新放进只在手动时才执行的分支，也不要跨周期缓存 `rc`。

```c
#include "App/common/input/app_input.h"

static float manual_speed;
static const drv_dbus_binding_t controls[] = {
    {RC_WHEEL, &manual_speed, 2.0f},
};

void update_manual_targets(void)
{
    DRV_DBUS_APPLY(app_remote_manual_data(), controls);
}
```

这里的目标变量只存手动指令。机构在手动模式下使用它，切到 CAN 或自动模式后由相应控制源提供目标。需要加挡位时，可把上一例的取帧语句换成 `const drv_dbus_data_t *rc = app_remote_manual_data();`。

### 给现有动作换绑

在 `remote_cfg.h` 中改 `BIND_AXIS(输入, 动作, 倍率, 死区)`，它会同时设置归一化值和有效位。已有动作的物理速度上限仍由对应控制器设置。

- 哨兵用 CH0 调半幅小陀螺转速，写 `BIND_AXIS(RC_CH0, OMEGA, 0.5f, 15);`。若不想同时平移，删掉 CH0 到 VX 的原绑定或用 `BIND_AXIS(RC_NONE, VX, 1.0f, 0);` 覆盖。
- 同一个拨杆还能保留原有功能。要独占它，先移走原来的控制源、坐标系或其他选择。例如装甲车底盘只有 S1 中挡才是手动，此时 S1 作手动轴会一直输出零。

表内每个开关都按**上、中、下**排列。DBUS 线上编码依次为 `1、3、2`。负号表示反向映射。

| 固件 | 控制源 | 其他开关 | 手动轴 |
| --- | --- | --- | --- |
| 哨兵云台 | S2 选手动、CAN、急停 | S1 选停止、仅摩擦轮、摩擦轮及拨弹轮 | CH0 / CH1 平移，滚轮调小陀螺转速，CH2 / CH3 控 yaw / pitch |
| 装甲车云台 | S1 选手动、自动、自动 | 自动时接收 PC 角度及机构位置目标 | CH0 伸缩，CH1 升降，CH2 / CH3 控 yaw / pitch |
| 装甲车底盘 | S1 选停止、手动、停止 | S2 选世界坐标、车体坐标、停止 | CH3 前进，−CH2 左移，−CH0 旋转 |
| 导航车底盘 | S1 选手柄、手动、CAN | S2 选世界坐标、车体坐标、保持坐标系。CAN 固定使用车体坐标 | CH3 前进，−CH2 左移，−CH0 旋转 |

哨兵底盘通过 CAN1 接收云台指令，无需再接 DBUS。装甲车底盘表中为默认的 DBUS 轮控模式。装甲车云台上电仍会独立执行 Yaw 回零，遥控映射在周期控制开始后生效。

### 另存一份配置

**只改一两个动作**时，复制[装甲车滚轮示例](../Self_core/Config/armored/armored_remote_wheel.h)。`app_remote_configure_default(cmd, rc, status)` 先应用当前板型默认值，再用 `BIND_AXIS` 覆盖想改的动作。示例仅将伸缩改到滚轮。滚轮无值时，原来的 CH0 也不会接管伸缩。未覆盖的动作继续用默认绑定。停用动作要用 `RC_NONE`，倍率设为零表示有效回中。

```powershell
cmake --preset ARMORED_Gimbal_Debug -B build/ARMORED_Gimbal_Wheel_Debug "-DBNGU_REMOTE_PROFILE=armored/armored_remote_wheel.h"
cmake --build build/ARMORED_Gimbal_Wheel_Debug
```

**重新定义整套操作**时，可参考[哨兵无滚轮示例](../Self_core/Config/sentry/sentry_remote_no_wheel.h)。S2 上挡手动，其他挡位停止。S1 上挡时 CH0 控平移，中挡调小陀螺转速（最大 ±5 rad/s），下挡停用 CH0。切换前先让 CH0 回中。CH1 和云台双轴仍独立工作。此配置关闭 CAN 控制和发射。默认哨兵仅在开机等待首帧时允许无遥控 CAN 巡扫，断联不会自动切入 CAN。

```powershell
cmake --preset SENTRY_Gimbal_Debug -B build/SENTRY_Gimbal_NoWheel_Debug "-DBNGU_REMOTE_PROFILE=sentry/sentry_remote_no_wheel.h"
cmake --build build/SENTRY_Gimbal_NoWheel_Debug
```

跨板型复制时要调整文件开头的目标检查。自己完整配置装甲或导航底盘时，记得设置坐标系，如 `cmd->frame = APP_REMOTE_FRAME_BODY;`。零初始化的坐标系表示底盘停止。需要同时停用其他手动机构时，也要将 `cmd->source` 设为 `APP_REMOTE_STOP`。

配置文件路径相对 `Self_core/Config`。CMake 会缓存选择，每份配置可用独立构建目录，重新配置时传入 `"-DBNGU_REMOTE_PROFILE="` 可恢复默认。烧录前核对 `BNGU remote profile` 日志和产物路径。使用 PowerShell 和主机 GCC 在仓库根目录运行 `./tests/input/run_tests.ps1`，可用 `-Compiler` 指定 GCC 路径。

## 7. CAN 控制数据速查

APP 板间数据均使用 CAN1 标准帧。下表列出常用哨兵命令；结构体、方向定义及各反馈字段见 [API 参考](API_Reference.md)。

| ID | 接收端 | 含义 |
| --- | --- | --- |
| `0x111` | 底盘 | 底盘速度命令：`int16_t vx, vy, vz, power_pct`。 |
| `0x112` | 云台 | 底盘功率反馈：`int16_t`，功率 × 100。 |
| `0x119` | 云台 | 底盘 z 轴角速度反馈：`float`，rad/s。 |
| `0x120` | 云台 | 雷达/上位机底盘速度命令；CAN 挡位时转发为 `0x111`。 |
| `0x121` / `0x125` | 云台 | yaw/pitch 角度增量，两个 `float`，rad；分别为不射击/射击模式。 |
| `0x123` / `0x127` | 云台 | yaw/pitch 绝对角度，两个 `float`，rad；前者不改变发射状态，后者请求发射。 |
| `0x129` | 云台 | 发射命令，DLC 4；前两字节是 `shoot_switch` 和 `retreat`。 |
| `0x122` / `0x124` | 底盘 | 云台角速度/角度反馈，各两个 `float`。 |
| `0x126` / `0x233` | 底盘 | 发射机构反馈 / 云台控制姿态四元数（ZYX，w/x/y/z ×30000）。 |
| `0x139` | CAN1 监听端 | 与控制和 `0x124` 同源的 yaw、pitch，两个小端序 `float32`，单位度；不含 roll。 |

多字节字段按 STM32 小端序布局。云台就绪且当前选择 CAN 时，200 Hz 调度使用最近 100 ms 内的 `0x120` 推进速度斜坡，将平移速度从云台坐标系转换到底盘坐标系后发送 `0x111`。

IMU 位于小 yaw 平台，不随 pitch 转动，先消除固定竖装旋转，再沿用等效水平 IMU 的云台轴映射：控制 pitch 为补偿后的 IMU roll 加上 pitch 编码器相对机械零位的角度；yaw 为补偿后的 IMU yaw，云台 roll 为负的补偿后 IMU pitch。`0x124`（rad）、`0x139`（度）和 `0x233`（ZYX 四元数）均取同一组控制姿态，状态发送始终按 200 Hz 调度，不要求接入小电脑或选择 CAN 控制源。四元数解码须除以 30000、归一化并按 ZYX 反解。坐标定义、编码器补偿模型及帧布局详见 [CAN 协议](CAN_Protocol.md#云台姿态的统一基准)。

## 8. VOFA+ 调试

云台板通过 USART1 每个 200 Hz 发射周期发送 8 个 `float`。帧尾为 JustFloat 标记 `00 00 80 7F`，帧长 36 字节。通道定义如下：

| 通道 | 内容 | 单位 |
| --- | --- | --- |
| 0 / 1 | 拨弹轮目标 / 实际转速 | rad/s |
| 2 / 3 | 左摩擦轮目标 / 实际转速 | rad/s |
| 4 / 5 | 右摩擦轮目标 / 实际转速 | rad/s；目标为负值 |
| 6 | 右摩擦轮反馈电流原始值 | 驱动反馈单位 |
| 7 | 云台控制 pitch（与 0x139 pitch 相同，含编码器补偿） | 度 |

VOFA 端串口设为 115200 baud、8N1，数据格式选择 JustFloat 并添加 8 个浮点通道。发送接口是非阻塞的：前一帧尚未完成时，新帧会以 `DRV_VOFA_ERR_BUSY` 返回并被跳过。

## 9. 排查顺序

1. **固件构建失败**：检查 CMake、Ninja 和 `arm-none-eabi-gcc` 是否可执行；切换板型后使用干净的构建缓存。
2. **CAN 无反馈**：确认 CAN1/CAN2 接线、终端电阻、波特率及电机反馈 ID；检查板型对应的 CAN 过滤器和总线选择。
3. **云台 IMU 无更新**：检查 BMI088 的 SPI1 连线、PA4/PB0 片选、DMA 配置，以及校准期间是否保持静止。
4. **DBUS 无输入**时，先检查 USART3 RX、DMA 和实际编译的映射。默认哨兵 S2 下挡急停，上挡使用 DBUS，中挡使用 CAN。
5. **两板控制不通**：先确认 CAN1 物理链路，再按 `0x120`/`0x111`、`0x119` 和云台反馈 ID 检查报文方向与格式。
6. **VOFA 曲线无数据**：检查 USART1 TX 到上位机 RX 的连接；串口设为 115200 baud、8N1，解析选择 JustFloat，并配置 8 个通道。

调试时可在 `app_control_1khz()`、哨兵控制入口、CAN RX 回调和 VOFA 发送结果处设置断点。底盘和云台的电机 ID、电机方向、编码器零位、PID 参数及限位均以 `Self_core/App/sentry/app_sentry_common.h` 和相应控制文件为准。

遥控器控制哨兵底盘时可在 `gimbal_send_chassis_cmd()` 观察发送。`gimbal_forward_chassis_speed_cmd()` 专用于小电脑 `0x120` 转发，手动模式会跳过该分支。云台每 5 ms 先提交底盘命令，再提交姿态反馈。CAN1 软件缓冲处理三个硬件邮箱不足的情况。

可在 Watch 中检查以下字段（累计计数应让程序运行一段时间后再暂停比较）：

| Watch 表达式 | 判断依据 |
| --- | --- |
| `app_sentry_gimbal_debug.chassis.input_source` | `1`=DBUS、`3`=CAN、`2`=急停。遥控器正常控制时应为 `1`。 |
| `app_sentry_gimbal_debug.chassis.vx_tar_speed` / `vy_tar_speed` / `vw_tar_speed` | 摇杆/拨轮变化时目标应随之变化；旋转字段单位为 0.001 rad/s。 |
| `app_sentry_gimbal_debug.chassis_tx.tx_attempt_count` / `tx_accept_count` / `tx_fail_count` | DBUS/急停模式下尝试与接受计数应增加；失败计数正常应为 0。 |
| `app_sentry_gimbal_debug.chassis_tx.tx_can_skip_count` | 增加说明选择了 CAN 控制源，遥控器发送路径被跳过。 |
