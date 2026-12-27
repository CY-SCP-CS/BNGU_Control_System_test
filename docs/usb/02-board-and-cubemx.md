# 02 从 J7 到 48 MHz，读图并配置 CubeMX

目标是让电脑看到一个名为 `BNGU Board C CDC` 的全速 USB 设备。先拿原理图确定硬件允许哪些选择，再用 CubeMX 生成底层代码。已经有本工程时，直接打开 [BNGU_Control_System.ioc](../../BNGU_Control_System.ioc) 对照检查即可，**不需要重建工程**。

## 1. 在三份图纸里找到同一个接口

这三份资料用不同的方法标记硬件。手册的 ④ 是面向使用者的接口编号，原理图的 J7 是连接器位号，PA11 是芯片的端口号，C15 是这颗 BGA 芯片的焊球位置。它们不能相互代填。

| 资料 | 翻到这里 | 找什么 |
| --- | --- | --- |
| 《RoboMaster 开发板 C 型用户手册》 | 印刷第 3 页、PDF 第 5 页 | ④ Micro USB、复位按键、BOOT 配置接口和 SWD 下载接口 |
| 同一手册 | 印刷第 7～8 页、PDF 第 9～10 页 | BOOT 跳线、全速 USB 原理图、USB 单独供电的限制 |
| 同一手册 | 印刷第 11、17 页、PDF 第 13、19 页 | 外壳 UART 丝印与芯片编号的对应关系、板载资源与引脚 |
| 《RoBoMaster 开发板 C 型原理图》 | PDF 第 5 页，图框 Sheet 6/8 | J7、X1、R58、R65、供电与保护电路 |
| 同一原理图 | PDF 第 3、7 页，图框 Sheet 4/8、8/8 | U12A 的引脚，沿网名查 PA9 和串口连接器 J30 |
| 《RoboMaster 开发板 C 型位号图》 | Top 面右侧，LS1 与 J31 之间 | J7 的实体位置。背面可以找到 D6。核对图纸即可，无须拆板 |

### 1.1 从插座逐根追线

原理图中的同名网络彼此连通，跨页也成立。先找 `J7`，沿第 2、3 脚往外走，记下网名，然后去 U12A 一页搜索网名。

```text
电脑侧            C 板 J7                 板上网络                       STM32F407
VBUS  ─────────   1  ── L6 ── VCC5V_USB ── D6 ── VCC_5V ── U4 ── VCC_3V3
D−    ─────────   2  ── R58 (0 Ω) ────── USB_DM ───────────────── PA11 / C15
D+    ─────────   3  ── R65 (0 Ω) ────── USB_DP ───────────────── PA12 / B15
ID                4  ─────────────────── USB_OTG ──────────────── PA10 / D15
GND   ─────────   5  ─────────────────── GND
```

- D+ 和 D− 一起传输差分信号。两根线都参与发送和接收，接线不能照搬 UART 的 TX、RX 交叉规则。R58 和 R65 标注为 0 Ω。D8、D9、D35 在接口附近提供保护。
- D7 是供电线上并联的保护器件，供电通路经过 D6。图中标注 NC 的 R211、L12 不应按已经装配的通路计算。
- 第 4 脚给 OTG 角色识别使用。本工程固定做设备，PA10 无须参与角色切换。板上有 ID 线，也不能据此推断它具备给 U 盘提供受控 5 V 的主机供电电路。
- OTG_FS 的全速收发器集成在 MCU 内，控制器管理 D+ 上拉。GPIO 选择 `No pull` 与这个内部 USB 上拉并不冲突。详见 [ST RM0090 第 34 章](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1246)。

### 1.2 最容易选错的 VBUS sensing

VBUS 是电脑从插座过来的 5 V 电源。VBUS sensing 是芯片另用一个输入来判断主机电源是否存在。**插座能给板子供电，不代表 MCU 的检测脚能读到这路电压。**

F407 的 OTG_FS 可在 PA9 检测 VBUS。本板的 PA9/E15 经 R70（12 Ω）接到 J30 的 2 脚，工程把它配置成 `USART1_TX`，PB7 为 RX。手册还特别注明，外壳标的 UART2 才对应芯片 USART1。因此保留 PA9，关闭 `Activate_VBUS` 或 `VBUS sensing`。不要把 J7 的 5 V 跳接到 PA9。PA8 已用作 I2C3_SCL，也不输出 USB SOF。CAN1 继续走 PD0、PD1。

这个选择带来两条限制。

1. **USB 单独供电的台架**。手册说明 J7 只供到 `VCC_5V` 一侧，能带 MCU 和部分外设，不能保证 `VCC_5V_M` 上的 PWM 外设等工作。收发实验使用裸板，不用 USB 给整车供电。描述符中声明的 100 mA 是配置值，实际工作和挂起电流需要测量。
2. **外部电源维持 MCU 工作时**。拔掉 USB 线后没有独立的 VBUS 边沿通知，芯片可能只观察到总线静默。总线挂起、电缆拔出、关闭串口软件是三种不同事件。不要用 `ready` 或 DTR 单独做在位检测或安全联锁。若产品需在自供电下符合 USB 连接与功耗要求，要设计可靠的 VBUS 检测和上拉控制，按实际电源设计修改描述符并做电气验证。参阅 [ST AN4879 的 VBUS 检测说明](https://www.st.com/content/st_com/en/technical-documents/an4879-introduction-to-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics_asset/chunk-003-topic-an4879-vbus-sensing-detection.html)。

### 1.3 同一接口为什么有时叫 DFU，有时叫 COM

复位时，BOOT 脚决定由谁执行 USB 程序。按手册的默认跳线，BOOT0 和 BOOT1 都为低，用户 Flash 中的应用启动。烧录了本分支固件，才能由该应用提供 CDC。BOOT0 为高、BOOT1 为低再复位会进入芯片系统存储器，可用 ROM 提供的 DFU 下载固件。下载后恢复默认跳线并复位。**DFU 已能识别，只能证明下载路径可用，无法验证用户应用的 PLLQ 和描述符。**

## 2. 只改一个分频，为什么 USB 就有了 48 MHz

先看原理图的 X1。外部石英晶振是 12 MHz，CubeMX 的输入值必须与实物一致。再看主 PLL。M 是输入分频，N 是倍频，P 和 Q 是两个独立的输出分频。

```text
12 MHz HSE ── ÷6 ── 2 MHz ── ×168 ── 336 MHz VCO ──┬── ÷2 ── 168 MHz SYSCLK
                                                    └── ÷7 ──  48 MHz USB FS
```

用计算器做两次除法。原配置 `Q = 4` 得到 336 ÷ 4 = 84 MHz，CPU 可以正常运行，USB 时钟却不符合要求。现在 `Q = 7`，USB 得到 48 MHz，P 仍是 2。USB 全速在线上每秒传 1200 万位，48 MHz 是外设所需的时钟，两者单位和用途不同。全速时钟有精度要求，CubeMX 显示 48 只证明分频算式成立。[RM0090 第 34 章](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1247)给出了时钟要求。

| 路径 | 本工程结果 | 如何检查其他外设 |
| --- | ---: | --- |
| SYSCLK 和 HCLK | 168 MHz | CPU 主频保持不变 |
| APB1 / APB1 定时器 | 42 / 84 MHz | TIM14 的更新率仍为 84 MHz ÷ (83 + 1) ÷ (999 + 1) = 1 kHz |
| APB2 / APB2 定时器 | 84 / 168 MHz | 原 SPI、USART 与定时器分频可沿用 |
| PLLQ 输出 | 48 MHz | F407 的 SDIO、RNG 也使用这一路，将来启用它们时一起核对 |

在[离线实验](lab.html)把 Q 从 7 拖回 4。观察 CPU 和 USB 两个读数，先预测哪一个会变，再看结果。

## 3. 一步一步点 CubeMX

本项目验证环境是 **STM32CubeMX 6.18.1、STM32Cube FW_F4 V1.28.3**。不同版本的菜单分组和参数英文名可能变化。下面每一步都给出生成后的核对位置。想从空工程练习时，在另一个目录用 MCU Selector 选择 `STM32F407IGHx`、UFBGA176 封装，先保留 Serial Wire 调试，再按同样的步骤配置。不要拿空工程覆盖机器人项目。

### 第 1 步，选择晶振和 PLL

1. 在 **Pinout & Configuration → System Core → RCC**，将 HSE 设置为 **Crystal/Ceramic Resonator**。PH0、PH1 接板载晶振。`Bypass` 适用于外部直接送入时钟的硬件。
2. 打开 **Clock Configuration**，输入 HSE = 12 MHz，PLL Source 选 HSE。设 M = 6、N = 168、P = 2、Q = 7。System Clock Mux 选 PLLCLK。
3. AHB Prescaler 选 ÷1，APB1 选 ÷4，APB2 选 ÷2。检查上一节的四行结果。若工具自动求解改了别的分频，先逐个复核，再保存。
4. 打开生成后的 [main.c](../../Core/Src/main.c)，在 `SystemClock_Config()` 中核对 `RCC_PLLSOURCE_HSE`、`PLLM = 6`、`PLLN = 168`、`RCC_PLLP_DIV2` 和 `PLLQ = 7`。只改 C 文件，下次生成就会丢失。

### 第 2 步，启用 USB 控制器

在 **Connectivity → USB_OTG_FS** 选 **Device_Only**。先看引脚图是否仍保留 PA9 和 PA8，接着检查参数。

| 选项 | 当前设置 | 作用 |
| --- | --- | --- |
| Mode / Speed / PHY | Device Only / Full Speed / Embedded | 板上 D−、D+ 直接接片内收发器 |
| PA11 / PA12 | DM / DP，AF10，No pull，Very High | 引脚由 USB 外设驱动。GPIO 的速度档位不决定 USB 协议速率 |
| VBUS sensing | Disable | 适配第 1 节所示的电路 |
| SOF 输出和 SOF 事件回调 | 关闭 | 保留 PA8，不需要用每帧事件做业务调度。总线本身仍有 SOF |
| DMA / Low Power / LPM | 均关闭 | 通过 FIFO 和普通 USB 中断搬运，本例不让 MCU 因 USB 挂起进入深度睡眠 |
| NVIC → USB On The Go FS global interrupt | Enable，抢占优先级 2，子优先级 0 | 本工程分组为 4，数值较小的 TIM14、CAN 和 SPI1 等中断可以抢占 USB |

核对 [usbd_conf.c](../../USB_DEVICE/Target/usbd_conf.c) 的 `HAL_PCD_MspInit()` 和 `USBD_LL_Init()`。前者设置引脚、外设时钟和 NVIC，后者填写 `hpcd_USB_OTG_FS.Init` 并设置 FIFO。再在 [stm32f4xx_it.c](../../Core/Src/stm32f4xx_it.c) 搜索 `OTG_FS_IRQHandler`，应只分发一次 `HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS)`。这里不要再手写一份相同的中断入口。

### 第 3 步，给硬件选一种电脑能理解的功能

进入 **Middleware and Software Packs → USB_DEVICE**，将 Class For FS IP 设成 **Communication Device Class (Virtual Port Com)**，即 CDC。只开上一步的硬件还没有向主机声明设备的功能。

| 配置项 | 当前值 | 生成结果 |
| --- | --- | --- |
| `APP_RX_DATA_SIZE` | 64 | `UserRxBufferFS` 一次可以接下一个完整全速批量包 |
| `APP_TX_DATA_SIZE` | 256 | `UserTxBufferFS` 能保留一笔最多 256 字节的发送 |
| `USBD_MAX_NUM_INTERFACES` | 2 | CDC 的通信管理接口和数据接口 |
| `USBD_MAX_NUM_CONFIGURATION` | 1 | 主机选择配置值 1 |
| `USBD_SELF_POWERED` / `USBD_LPM_ENABLED` | 0 / 0 | 当前声明总线供电，未启用 LPM |
| Manufacturer / Product | `BNGU` / `BNGU Board C CDC` | USB 字符串描述符。设备管理器也可能显示系统驱动的通用名称 |
| VID / PID | `0x0483` / `0x5740` | 沿用 ST 模板的开发值，十进制为 1155 和 22336。部署或分发产品前应使用有权使用的组合 |

上述部分参数沿用固件包默认值，`.ioc` 可能省略默认项。以 [usbd_cdc_if.h](../../USB_DEVICE/App/usbd_cdc_if.h)、[usbd_conf.h](../../USB_DEVICE/Target/usbd_conf.h) 和 [usbd_desc.c](../../USB_DEVICE/App/usbd_desc.c) 为最终核对点。序列号由 `Get_SerialNum()` 读取 MCU UID 派生。多块板可能共用 VID/PID，识别时再检查序列号及实际拔插变化。

### 第 4 步，保留业务代码并生成

1. **Project Manager → Project** 保持项目名 `BNGU_Control_System`、Toolchain / IDE 为 **CMake**，固件包固定 FW_F4 V1.28.3。保留 Stack Size `0x1000`、Heap Size `0x200`。不要把别的工程的 `.ioc` 覆盖到这里。
2. **Project Manager → Code Generator** 勾选 **Keep User Code when re-generating**，保留现有的按外设生成 `.c/.h` 设置。该工程会删除不再使用的旧生成文件，手写驱动放在 `Self_core`。
3. 保存后点 **GENERATE CODE**。核对 [usb_device.c](../../USB_DEVICE/App/usb_device.c) 和 [usbd_cdc_if.c](../../USB_DEVICE/App/usbd_cdc_if.c) 是否存在，`main()` 中 `MX_USB_DEVICE_Init()` 在 `app_init()` 前，且只调用一次。
4. 重新加载 CMake 或 Keil 工程，再做一次完整构建。`.ioc` 当前生成的是 CMake。仓库另行维护了四个 Keil 目标，直接打开现有 [uvprojx](../../MDK-ARM/BNGU_Control_System.uvprojx) 即可。**验证过的生成路线是保持 CMake 选项**。切换到 MDK 再生成可能改写自定义分组和目标，要单独审查。

## 4. 用十六进制把配置反查一遍

下面的数据来自本工程随附的描述符代码和主机测试。它们是程序应当返回的值，实物上可以再用 USBView 或 `lsusb -v` 对照。

```text
设备描述符，18 字节
12 01 00 02 02 02 00 40 83 04 40 57 00 02 01 02 03 01

配置描述符开头，9 字节
09 02 43 00 02 01 00 80 32
```

从左往右读。设备描述符的 `12` 是十六进制 18，`01` 表示设备描述符。`00 02` 是小端的 `0x0200`，标识 USB 2.0。接着是类、子类和协议 `02 02 00`，EP0 最大包长 `40` 等于 64。`83 04` 和 `40 57` 分别是 VID 和 PID。末尾的 `01 02 03` 是厂商名、产品名和序列号的字符串索引，最后 `01` 表示一种配置。

配置开头的 `43 00` 是总长 67 字节，含从属的接口、类功能和端点描述符。主机可以先取 9 字节，再按总长读 67 字节。后一次 EP0 要分 64 + 3 两包返回。`02` 表示两个接口，`01` 是配置值，`80` 表示当前总线供电且未声明远程唤醒。`32` 是十进制 50，按 USB 2.0 每单位 2 mA 换算成 100 mA。字段定义参见 [USB 2.0 规范第 9 章](https://www.usb.org/document-library/usb-20-specification)。

| 通道 | 描述符字节 | 本工程用法 |
| --- | --- | --- |
| EP0 双向控制 | 设备描述符的 `bMaxPacketSize0 = 0x40` | 标准请求、CDC 线编码、DTR 和 RTS，所有设备都要有 |
| 接口 0，`0x82` | `07 05 82 03 08 00 10` | Interrupt IN，最大包长 8，间隔 16 帧。当前固件不主动发送串口状态通知 |
| 接口 1，`0x01` | `07 05 01 02 40 00 00` | Bulk OUT，主机写给设备，最大 64 |
| 接口 1，`0x81` | `07 05 81 02 40 00 00` | Bulk IN，主机从设备读，最大 64 |

接口 0 的 Union 功能描述符把管理接口 0 和数据接口 1 关联到一起。具体字节在 [ST CDC 类的 USBD_CDC_CfgDesc](../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c) 中。主机测试的 [test_descriptors()](../../tests/usb/host/test_usb_cdc.c) 从 EP0 校验返回内容。你今后主动修改产品名、VID/PID 或接口时，也要让测试中的期望值与设计一致。

**延伸阅读，为什么有了端点还要分 FIFO？** OTG_FS 内部有 320 个 32 位字的 FIFO 空间，共 1280 字节。目前 `USBD_LL_Init()` 把 RX 设为 `0x80` 字、EP0 TX 设为 `0x40` 字、EP1 TX 设为 `0x80` 字，恰好用完。应用的两个 1024 字节队列另占普通 RAM。将来要实际发送 EP2 通知时，需要在 320 字以内重新分配并验证 TX2、通知内容及完成回调。仅向描述符添加端点不会自动给它分配 FIFO。

## 5. 让下一次 Generate Code 仍可用

CubeMX 记录的是配置，生成器只会按模板保留特定用户区。这里有三种代码所有权。

| 归谁维护 | 文件或区域 | 下次修改时怎么做 |
| --- | --- | --- |
| CubeMX 和 ST | HAL、USB Device Library、描述符、初始化、`cmake/stm32cubemx/CMakeLists.txt` | 优先在 `.ioc` 配置，不直接手改库函数 |
| CubeMX 文件内的用户区 | `main.c` 的 Includes、PD、2、3，`usbd_cdc_if.c` 的 INCLUDE、PRIVATE_DEFINES、PRIVATE_FUNCTIONS_DECLARATION、3、4、5、6、7、13、PRIVATE_FUNCTIONS_IMPLEMENTATION，`usbd_conf.c` 的 2、3 | 保留标记，CDC 适配函数和类回调都放在对应用户区 |
| 本项目 | [BSP](../../Self_core/Bsp/bsp_usb_cdc.c)、[回显应用](../../Self_core/App/common/diagnostic/app_usb_echo.c)、根 [CMakeLists.txt](../../CMakeLists.txt)、四个 Keil 目标、测试和教程 | 新增源文件时核对两套构建系统 |

先保证你能恢复自己的改动，再生成。下面命令在仓库根目录运行。第一条只读检查，第二条会复制固件工程到 `build` 下临时目录，在副本里连续执行两轮加载、保存和生成，再和原文件比较。路径换成本机的 Windows 版 CubeMX。命令行方式见 [STM32CubeMX 用户手册 UM1718](https://www.st.com/resource/en/user_manual/dm00104712-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf#page=48)。

```powershell
python tests/usb/check_project.py
python tests/usb/check_project.py --cubemx "D:\stm32\STM32MX\SOFTWEAR\STM32CubeMX.exe" --rounds 2
```

脚本会比较当前选定的 140 个文件，统一 CRLF/LF，并忽略 CubeMX 6.18.1 在生成的 CMake 库名后附带的一处回车和制表符。其他差异会列出文件名。把 `--keep-generated` 加到第二条命令末尾，可保留副本，再进入打印出的目录独立编译。默认运行结束后清理临时目录。升级 CubeMX、固件包，关闭再重新启用 CDC，或修改生成工具链，都可能改变用户区模板和文件列表，改动后需要重新验证。

### 下次需求变化，先决定该改哪一层

| 需求 | 修改位置 | 需要一起检查的地方 |
| --- | --- | --- |
| 改 PA11、PA12、时钟或 CDC 缓冲区 | `.ioc` | 重新生成，检查适配层编译期断言和描述符 |
| 更换 USB 设备库 | `usbd_cdc_if.c` 中的适配函数 | 静态缓冲区、回调时机、在途所有权、OTG_FS 临界区 |
| 调整收发队列容量 | `bsp_usb_cdc.h` | 链接报告、满队列测试、接收恢复阈值和示例中的容量计算 |
| 新增遥测格式、命令字或业务超时 | Drv 的协议模块和适配文件，App 中的调度入口 | 只使用公共 BSP 接口，确保同一字节流只有一个解析入口 |

`USB_DEVICE/App` 是 CubeMX 生成的 USB 适配目录，`Self_core/App` 是本工程的机器人应用层。两者同名，职责不同。工程检查会限制私有回调头的引用范围，主机测试还会在没有 ST 中间件目录时单独编译驱动。

[回到导读](README.md) · [下一章，沿着 5 个字节读源码](03-driver.md)
