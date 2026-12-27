# 04 编译、上板、验证和定位故障

**实验目标**是在电脑上发现属于 C 板的端口，发出一段含零字节的二进制数据，收到长度和内容都相同的回答。每一步都只回答一个问题。先跑不需要硬件的检查，再按自己的下载条件选择 SWD 或 DFU。

## 1. 先在电脑上做三个检查

从仓库根目录执行。需要 Python 3、电脑端 C11 编译器和 pyserial。只有串口脚本需要 pyserial，尚未安装时可在当前 Python 环境中执行 `python -m pip install pyserial`。固件另需 CMake、Ninja 和 GNU Arm 工具链，或现有 Keil 工程。

```powershell
python tests/usb/check_project.py
python tests/usb/host/run.py
python tests/usb/echo_test.py --self-test
```

| 检查 | 实际跑了什么 | 通过说明 |
| --- | --- | --- |
| [check_project.py](../../tests/usb/check_project.py) | 核对 `.ioc`、时钟计算、用户区、中断、CMake 与 4 个 Keil 目标 | 关键配置和文件引用符合预期。加 `--cubemx` 才会在临时副本中真正执行 Generate Code |
| [host/run.py](../../tests/usb/host/run.py) | 先[独立测试 BSP](../../tests/usb/host/test_usb_port.c)，再编译实际 CDC 适配层、ST 协议栈和教程代码。模拟 HAL、NVIC 和主机事件 | 能处理提交失败、抢占、快速重连、枚举、描述符、满队列、ZLP 及连续数据 |
| [echo_test.py](../../tests/usb/echo_test.py) 的 `--self-test` | pyserial 内存回环，完全不打开板子 | 检查脚本自己能生成、写出、读回和核对数据 |

电脑端测试需要能生成本机可执行程序的编译器。若默认 `gcc` 不是电脑用的 GCC，PowerShell 可以先设置 `$env:CC` 指向本机 GCC 或 Clang 可执行文件。不要给这一步指定 `arm-none-eabi-gcc`。真实板子上的时钟、收发器、供电质量、线缆和操作系统驱动仍需要后面几步来验证。

## 2. 选对固件

### 2.1 首次测试用独立 Echo

```powershell
cmake --preset SENTRY_Chassis_Debug -B build/usb-cdc-echo -DBNGU_USB_CDC_ECHO=ON
cmake --build build/usb-cdc-echo --parallel 4
Get-ChildItem build/usb-cdc-echo/BNGU_USB_CDC_Echo.*
```

配置日志应出现 `USB CDC echo test enabled`。预设提供已有的 MCU、车组和工具链配置。编译开关让程序跳过 `app_init()`、`bsp_tim_it_start(&htim14)` 和 `app_control_process()`。GPIO、CAN、串口、定时器等基础初始化仍然会执行。**先隔离实际负载，再做台架实验。**

本机 GNU Arm 构建会产生 `build/usb-cdc-echo/BNGU_USB_CDC_Echo.elf` 和带地址的 `BNGU_USB_CDC_Echo.hex`。ELF 保留符号，适合调试。HEX 便于下载。开关保存在各自构建目录的 CMake 缓存里，独立 `-B` 可以避免把常规目录变成测试目录。

### 2.2 需要正常应用时

```powershell
cmake --list-presets
cmake --preset SENTRY_Chassis_Debug -DBNGU_USB_CDC_ECHO=OFF
cmake --build --preset SENTRY_Chassis_Debug --parallel 4
```

这只是哨兵底盘示例，恢复应用时按[目标对照表](../../cmake/README.md)选你自己的板型和车组。常规文件为 `build/<预设名>/BNGU_Control_System.elf`。**正常应用不会自动回显，也不会主动把 VOFA+ 改到 USB。** 如果只测试枚举，正常应用不回复 `PING` 属于预期。

使用 Keil 时，打开 [BNGU_Control_System.uvprojx](../../MDK-ARM/BNGU_Control_System.uvprojx)，选目标并执行 **Rebuild all target files**。现有四个目标默认都是正常应用。调试回显时，可在副本中复制一个目标，给它单独的输出目录和名称，在 C/C++ 的 Define 中追加 `BNGU_USB_CDC_ECHO=1`，保留原有宏，再完整重建。开关由 `main.c` 选择运行路径，BSP 无需知道运行的是哪个应用。本次验证另建的 Keil 实验目标只在构建副本中。

## 3. 把固件放到目标板

**准备**。下载会改写目标 Flash。确认当前固件或配置有可恢复副本，核实目标板型号，断开外部动力、执行器、CAN、外接负载和可能反向供电的连线。使用可靠的数据线。避免把两个电源输出直接并联。若要验证单独由 USB 供电的效果，先排除调试器额外供电。不要带电挪动 BOOT 跳线。

下面两条路径选一条即可。操作以 [STM32CubeProgrammer 手册 UM2237](https://www.st.com/resource/en/user_manual/dm00403500.pdf#page=37) 和 C 板用户手册印刷第 7～8 页为依据。此处写的是实物操作步骤。

### 方案 A，有 ST-LINK 或现成 SWD 调试器

1. 按板上 SWD 定义和调试器说明核对 GND、SWDIO、SWCLK 及目标电压参考，保持默认 BOOT。PA13、PA14 用于 SWD。核实调试器供电方式后再给板子上电。
2. 使用 ST-LINK 时，在 STM32CubeProgrammer 选 ST-LINK、SWD，点 **Connect**。先确认读到的芯片和 Flash 容量符合目标。也可以使用已有调试器的下载工具。
3. 进入 **Erasing & Programming**，选择 `BNGU_USB_CDC_Echo.hex`，勾选 **Verify programming**。核对本工程链接到 `0x08000000`，HEX 已带地址。无需为这个实验改 Option Bytes 或执行整片擦除。
4. 确认目标和文件后执行 **Start Programming**，等待校验通过。让 CPU 退出断点并运行，必要时复位。此后测试电脑与板子的通信时，接的是板上 **J7**。调试器自己的 USB 串口不代表板上 CDC。

### 方案 B，使用板载 J7 进入 ROM DFU

1. 断电，按手册把 BOOT0 设为 1、BOOT1 设为 0。接入 J7 数据线，上电或复位。此时预期出现 STM32 的 DFU 设备。
2. 在 STM32CubeProgrammer 选择 **USB**，刷新，选中对应 DFU 设备并连接。核对芯片后，按方案 A 第 3、4 步选 HEX、下载和校验。
3. 断开下载连接并断电，恢复默认 BOOT0 = 0、BOOT1 = 0，再上电复位。从 Flash 启动后，DFU 设备应离开，应用提供的 CDC 设备才会出现。

ROM 内的下载程序和本工程各自初始化 USB。若卡在 DFU，先查跳线和复位，别急着改 CDC 代码。可对照 [ST AN2606 的 STM32F40xxx/41xxx 启动流程](https://www.st.com/resource/en/application_note/CD00167594.pdf#page=168)。

## 4. 先证明确实枚举了

1. 接板前执行一次 `python tests/usb/echo_test.py --list`，接入 J7 后再执行一次。`--list` 只列端口，不发送测试字节。用前后差异锁定这块板。
2. Windows 打开设备管理器，查看“端口（COM 和 LPT）”。兼容的系统可由 [Usbser.sys](https://learn.microsoft.com/en-us/windows-hardware/drivers/usbcon/usb-driver-installation-based-on-compatible-ids) 接管 CDC ACM。界面可能显示通用的 USB 串行设备名称。打开属性查看硬件 ID 中的 `VID_0483` 和 `PID_5740`，结合序列号确认。不要凭 COM 号猜设备。
3. Linux 可用 `lsusb -t` 看是否显示 `12M` 和 `cdc_acm`，用 `lsusb -v -d 0483:5740` 对照描述符。串口常为 `/dev/ttyACM0`，以实际枚举为准。该驱动见 [Linux ACM 文档](https://docs.kernel.org/usb/acm.html)。
4. 想在 Windows 查看更完整的描述符，可用 [USBView](https://learn.microsoft.com/en-us/windows-hardware/drivers/debugger/usbview)。对照[第 2 章](02-board-and-cubemx.md)，找两个接口、一个通知端点和两个最大包长为 64 的数据端点。

**停在这里做个判断**。COM 口出现了，证明设备与主机完成了相当一部分控制通信。能否流畅读写，还要看下一步的两个批量端点和应用程序。

## 5. 再证明字节走了一个来回

### 5.1 手动发五个字节

在串口助手中选刚确认的端口，先用 115200、8 数据位、无校验、1 停止位，关闭硬件流控和本地回显，发送和显示都选十六进制。不要自动追加回车换行。输入左列的字节，检查结果。

| 发给 Echo 固件 | 预期收到 | 想检查的事 |
| --- | --- | --- |
| `50 49 4E 47 0A` | `50 49 4E 47 0A` | 对应 `PING` 加 LF，5 字节 |
| `00 01 7F 80 FE FF` | `00 01 7F 80 FE FF` | 零字节和非 ASCII 字节没有被截断 |
| `0D 0A 00` | `0D 0A 00` | 固件不会擅自改行尾或添加终止符 |

**排除假回显**。如果发送内容立刻出现两份，先关闭本地回显和“显示发送内容”。如果助手支持分别统计收、发字节，看 RX 计数是否真的增加。完成后关闭串口，让 Python 独占端口。

### 5.2 用脚本跨过所有关键长度

```powershell
python tests/usb/echo_test.py --list
python tests/usb/echo_test.py --port COM7 --rounds 3
python tests/usb/echo_test.py --port COM7 --rounds 3 --baud 9600 --no-dtr
```

**COM7 是示例。只向已确认烧录了 Echo 的串口运行。** Linux 将 `COM7` 换成实际设备路径。程序先发一次 `PING\n` 验证，再逐个测试以下长度。

```text
1   7   63   64   65   127   128   129   255   256   257
511   512   513   1023   1024   1025   4096
```

每轮 18 种长度，共 10056 字节，另有开头一次 5 字节探测。脚本核对每个字节、报告首个不匹配位置，最后检查是否多收到字节。4096 字节能经过 1024 字节队列，因为主机、驱动和主循环分批工作。固件一次调用 `bsp_usb_cdc_write(buf, 4096)` 仍会返回 `INVALID`。

第二次命令降低串口线编码并在测试前清除 DTR，验证读写不依赖它。某些串口驱动打开端口时可能短暂改变控制线。脚本打印的是每轮往返用时，包含操作系统、Python 和调度开销，不能据此宣称 USB 达到了某个线速。

### 5.3 再做三种有意义的现场实验

- **重新枚举**。关闭端口，按复位键，待端口重新出现后再跑一轮。随后试一次断开 J7 再接入。每次先确认实际端口，测试程序不要沿用失效句柄。
- **主机挂起与恢复**。让测试电脑按常规进入睡眠，唤醒后检查设备状态并重新打开端口。记录主机最终走的是 Resume 还是重新枚举。一次拔插无法覆盖所有电源状态。
- **保护原控制周期**。换回对应的常规目标，在隔离执行器的调试台上，分别观察 USB 未连接、已枚举、持续传输时的 TIM14 执行周期、最大耗时和队列峰值。持续收发需要先接入独立的读写业务，默认应用没有回显。可用现有调试计时或逻辑分析仪观察空闲调试脚，避免在中断里大量打印。

## 6. 看症状，找下一处断点

USB 有主机超时。长时间把 CPU 停在断点上会改变总线行为。排查枚举时优先看计数、变量快照和主机端日志。必须用断点时，先验证能到达该位置，再放行并重新插拔或复位。

| 现象 | 先检查 | 再深入一层 |
| --- | --- | --- |
| 板上电了，电脑完全没反应 | 换一根已验证能传数据的线，直连电脑，核对 J7 和 BOOT | 检查 CPU 是否运行，是否进入 `Error_Handler`，HSE 是否起振 |
| 只出现 DFU | BOOT0 恢复为 0 后重新复位 | 检查写入的是目标 Flash 中的正确固件 |
| 提示设备描述符请求失败 | 确认 12 MHz、M6/N168/P2/Q7、PA11/12 AF10、PA9 未被占成 VBUS | 查 `OTG_FS_IRQHandler`、`HAL_PCD_ResetCallback`、`HAL_PCD_SetupStageCallback` 和 EP0 |
| 有 VID/PID，没有 COM | 读配置描述符和两个接口，检查系统驱动绑定 | 查 `SET_CONFIGURATION` 和 `CDC_Init_FS` 是否发生 |
| COM 打不开 | 关闭其他串口程序，确认端口没有变 | Linux 查看设备权限，Windows 查设备状态，区分调试器和板载 USB |
| 能打开，发什么都无回复 | 核对文件名有 `Echo`，代码运行，关闭本地回显 | 从 `CDC_Receive_FS` 追到 `app_usb_echo_process`，再查 `tx_pending`、`tx_in_flight` |
| 开头能收，随后卡住 | 看 RX 空间是否小于 64，是否持续调用 `read` 和 `process` | 检查 `s_rx_paused`，确认主机也在读取，排除双向都等对方的情况 |
| 恰好 64 或 256 字节才卡 | 查看 `s_in_flight`、类的 `TxState` 和主机是否还有 IN 请求 | 查 `USBD_CDC_DataIn` 的 ZLP 分支及 `CDC_TransmitCplt_FS`，不要手工清忙标志 |
| 有偶发乱码、重复、少字节 | 用十六进制显示，检查实际长度、自动换行和本地回显 | 查指针生命周期、队列返回值和应用分帧，排除第二个发送入口 |
| Generate Code 后编译失败 | 核对生成工具链和 Keep User Code，执行 `check_project.py` | 核对 BSP、PCD、USB_DEVICE 和 ST 中间件是否各编译一次，检查 4 个 Keil 目标 |

如果能用调试器看寄存器，可以再对照 `RCC->PLLCFGR`、`RCC->AHB2ENR`、GPIOA 的 `MODER` 和 `AFR[1]`。观察 USB 的 `GCCFG.NOVBUSSENS`、设备地址和配置状态，避免往只读或写 1 清除的状态位随手写数。观察队列时更推荐在主循环保存 `bsp_usb_cdc_get_status()` 返回的快照，避免调试器在任意中断上下文执行函数。

## 7. 本分支的验证记录

以下是本次开发时的电脑端结果。它们可以作为下次修改驱动后的比较基准。

| 项目 | 结果 |
| --- | --- |
| CubeMX 6.18.1、FW_F4 V1.28.3 | 临时副本连续两轮真实生成，按[第 2 章的比较口径](02-board-and-cubemx.md)核对 140 个文件，两轮都一致 |
| GNU Arm GCC 14.3.1 | 4 个常规目标各 Debug、Release，加独立 Echo 共 9 份。原工作树和重生成副本均构建通过 |
| 固件内容 | 重生成前后 6 个常规镜像和 Echo 的 Flash 内容逐字节一致。两个云台镜像只差原有 `app_gimbal_comm.c` 的编译时间字符串。Echo 的 HEX 和 ELF 所载入的字节一致 |
| Keil Arm Compiler 6.24 | 在重生成副本中重建 4 个常规目标及独立 Echo，均为 0 个错误。核对 GCC、Keil 的 OTG_FS 向量、控制入口与回显入口 |
| 主机模拟 | 独立端口模拟提交失败及读写之间重连。实际 ST 栈覆盖描述符、控制线、满队列、ZLP、挂起、复位，逐字节核对 8197 字节发送与 131137 字节回显 |
| 其他检查 | 编译运行教程中的 PING、文本、日志、会话导出及 VOFA+ 示例。Python 回环、底盘控制、功率模型和原 VOFA 调试回归通过 |
| 硬件验收 | 本次没有连接到可供测试的目标板。未烧录，尚需确认真实枚举、收发、拔插、睡眠唤醒、功耗及控制时延 |

以 `SENTRY_Chassis_Debug` 为例，普通 RAM 从上一版 USB 的 84872 增至 84880 字节，Flash 从 124348 增至 124764 字节。这轮分别增加 8 和 416 字节。接入 USB 前的基线为 79192 和 100756 字节。链接报告无法代替运行时栈深度或控制周期测量。

**配置与日志说明**

- 原 `framework` 的 Keil 云台目标还编入了只供哨兵底盘使用的 `app_sentry_chassis.c`，单独构建时缺少 `app_chassis_imu`。本分支在独立提交中只把该文件从云台目标的构建中排除，底盘目标保留。
- GCC 的 3 个未使用变量警告与基线相同。Keil 每个目标另报 20 条装甲车应用中的 NaN 与浮点选项警告。本次没有改动这些业务代码。
- 与原工程的生成日志对照，CubeMX 仍会提示部分 DMA、RTC 等导入信息。原先 84 MHz 的 48 MHz 时钟域提示已经消失。启用 USB 后新增 `PWREx_EnableUSBVoltageDetector` 模板查找警告。本机 `db/templates/usbdevice_c.ftl` 中对应调用受 STM32H7 条件保护，当前 F407 的 HAL 没有这一接口，生成结果也没有调用它。不要为消除日志给 F407 添加这个函数。

### 上板时可以复制这张记录表

| 检查项 | 实测结果 |
| --- | --- |
| 板号、固件版本、端口、操作系统、线缆 | 待填 |
| 正常插入、复位、重插后各自的 VID/PID、端口与速率 | 待填 |
| Echo 原始五字节、含零二进制、默认 3 轮 | 待填 |
| 9600 且 DTR 低的 3 轮、主机睡眠与恢复 | 待填 |
| 常规应用控制周期、最长执行时间、RX/TX 峰值 | 待填 |
| 已恢复正确板型的常规固件，BOOT 为默认状态 | 待填 |

[回到导读](README.md) · [返回驱动源码讲解](03-driver.md) · [下一章，业务接入](05-integration.md) · [离线交互实验](lab.html)
