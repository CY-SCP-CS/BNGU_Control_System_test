# 从一根 USB 线到自己的 STM32 驱动

**RoboMaster 开发板 C 型 · STM32F407IGHx · USB 2.0 Full Speed · CDC ACM**

想象你把 C 板接到电脑，打开串口助手，发送五个字节 `50 49 4E 47 0A`。怎样判断板子真的收到了？这五个字节在程序里经过哪些函数？为什么发 64 字节比发 63 字节多一步？这份教程用同一块板子、同一个工程和一个能逐字节验证的实验来回答。

本工程把 **J7 Micro USB 做成虚拟串口**。电脑是主机，板子是设备。你能用串口助手或 Python 传输任意字节。应用不占用额外 USART，也不用外接 USB 转串口模块。现有的 VOFA+ 仍走 USART1。这里没有实现 U 盘读写、键盘、USB 主机或应用内升级。

## 先选一条路线

| 你现在想做什么 | 从哪里开始 | 完成时能看到什么 |
| --- | --- | --- |
| 没接板子，先直观看概念 | 双击打开[离线交互实验](lab.html) | 改 PLLQ、拆包、填满接收队列，再亲手解除 NAK |
| 第一次学 USB | [01 · 从插线到读出数据](01-usb-fundamentals.md) | 解释 USB 1.x 到 USB4、Type-C、枚举、描述符、端点与四种传输 |
| 对照原理图配置 CubeMX | [02 · 从 J7 到 48 MHz](02-board-and-cubemx.md) | 逐项检查引脚、供电、时钟、中断、CDC 和 Generate Code |
| 自己写驱动或接业务 | [03 · 沿着 5 个字节读源码](03-driver.md) | 理解中断、环形队列、收发完成、背压及应用分帧 |
| 有板子，想看第一个字节回来 | [04 · 编译、上板和定位故障](04-lab.md) | 区分固件，跑二进制回显，找出收发停在哪一层 |
| 准备接入实际项目 | [05 · 用 USB 发命令、日志和遥测](05-integration.md) | 按队列余量发送长数据，隔离重连前后的请求，复用 VOFA+ |

## 先认清两份固件

| 固件 | 启动行为 | 电脑发送 `PING` 加换行后 |
| --- | --- | --- |
| 正常目标 `BNGU_Control_System.elf` | 初始化原有应用并启动 TIM14 控制，同时提供 CDC 收发接口 | 当前没有业务读取或回复这些字节，串口助手不会收到回答 |
| 独立实验 `BNGU_USB_CDC_Echo.elf` 或 `.hex` | 保留基础外设和 USB 初始化，跳过机器人应用和 TIM14 控制启动 | 返回相同的 `50 49 4E 47 0A`。不会变成 `PONG`，不会附加 `00` |

**为什么默认不回显？** 正常固件将数据交给接入它的业务。自动回显会把上位机发送的二进制命令混入遥测。当前没有把 USB 输入转发到 CAN、遥控器或执行器。正常固件无人读取时，RX 队列会在剩余空间不足 64 字节时暂停继续接收。

## 第一次动手

1. 有实物时先断开执行器、CAN 和外接负载，确认只在台架上使用裸板。下载会覆盖原应用，先保留可恢复的原固件。没有板子也可以做第 2 步和离线实验。
2. 在仓库根目录执行下面的命令。`python tests/usb/host/run.py` 需要电脑端 GCC 或 Clang，固件构建使用 `arm-none-eabi-gcc`。两个编译器面向不同处理器。

```powershell
python tests/usb/check_project.py
python tests/usb/host/run.py
cmake --preset SENTRY_Chassis_Debug -B build/usb-cdc-echo -DBNGU_USB_CDC_ECHO=ON
cmake --build build/usb-cdc-echo --parallel 4
```

3. 按[第 4 章的烧录与接线步骤](04-lab.md)把 `build/usb-cdc-echo/BNGU_USB_CDC_Echo.hex` 写到目标 C 板。用默认 BOOT 配置启动 Flash 程序，用支持数据的 Micro USB 线接 J7。
4. 安装 pyserial 后列出端口，确认拔插前后的变化。把下面的 `COM7` 换成**这块已烧录回显固件的板子**的端口，先关闭占用端口的串口助手。

```powershell
python tests/usb/echo_test.py --list
python tests/usb/echo_test.py --port COM7 --rounds 3
```

如果还没有实物，`python tests/usb/echo_test.py --self-test` 只会在电脑内存里检查收发脚本。能否在真实电脑上枚举、线缆是否可靠、带负载时的实时性，都要通过台架实验确认。

## 查代码时只记住三个入口

- [工程配置](../../BNGU_Control_System.ioc)决定 CubeMX 下次会生成什么。改时钟、引脚、类和中断，从这里开始。
- [bsp_usb_cdc.h](../../Self_core/Bsp/bsp_usb_cdc.h)给业务调用。短帧先看 `read`、`write`，长数据看 `write_some`。同一连接内的命令应答用 `read_session` 和 `write_session`。
- [main.c](../../Core/Src/main.c)说明它们何时运行。设备初始化一次，主循环每次调用 `bsp_usb_cdc_process()`。不要把这段工作移到 1 kHz 控制中断里。

本教程按当前分支随附的 ST 库和生成代码编写。板级依据为《RoboMaster 开发板 C 型用户手册》《RoBoMaster 开发板 C 型原理图》和《RoboMaster 开发板 C 型位号图》，[第 2 章](02-board-and-cubemx.md)给出翻页位置。
