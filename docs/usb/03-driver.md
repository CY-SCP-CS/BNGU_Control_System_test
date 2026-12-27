# 03 沿着 5 个字节读源码，再写自己的驱动

这一章先看已经能运行的回显模式，再亲手写一个只认识 `PING` 的小协议。第一次阅读时，先跳过 HAL 内部的寄存器，抓住两个问题。**此刻谁拥有这块内存？下一个事件由谁触发？**

## 1. 给每层分配一个问题

| 你想查的事 | 从哪里读 | 最值得搜的名字 |
| --- | --- | --- |
| 上电时谁启动 USB | [main.c](../../Core/Src/main.c)、[usb_device.c](../../USB_DEVICE/App/usb_device.c) | `MX_USB_DEVICE_Init` |
| 电脑看到什么设备 | [usbd_desc.c](../../USB_DEVICE/App/usbd_desc.c)、[usbd_cdc.c](../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c) | `USBD_FS_DeviceDesc`、`USBD_CDC_CfgDesc` |
| 标准请求如何处理 | [usbd_ctlreq.c](../../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c)、[usbd_core.c](../../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c) | `USBD_StdDevReq`、`USBD_LL_SetupStage` |
| 如何从寄存器到类驱动 | [stm32f4xx_hal_pcd.c](../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c)、[usbd_conf.c](../../USB_DEVICE/Target/usbd_conf.c) | `HAL_PCD_IRQHandler`、`HAL_PCD_DataOutStageCallback` |
| 怎样把 ST 的 CDC 接到项目 | [usbd_cdc_if.c](../../USB_DEVICE/App/usbd_cdc_if.c) | `USBD_Interface_fops_FS`、`CDC_Receive_FS`、`CDC_TransmitCplt_FS` |
| 如何保存数据、控制发送节奏 | [bsp_usb_cdc.c](../../Self_core/Bsp/bsp_usb_cdc.c) | `queue_push`、`arm_rx`、`bsp_usb_cdc_process` |
| 业务代码该用什么 | [bsp_usb_cdc.h](../../Self_core/Bsp/bsp_usb_cdc.h) | `read`、`write`、`write_some`、`get_status` |
| 怎样处理接收一半就重连 | [app_usb_echo.c](../../Self_core/App/common/diagnostic/app_usb_echo.c) | `session_id`、`read_session`、`write_session` |

ST 把 USB 协议栈、设备类、用户接口和芯片底层分开放置。换一个设备类时通常能复用 PCD 和协议栈核心。换一个芯片时要先核对时钟、引脚、PHY、FIFO 和中断。整体分层可对照 [ST UM1734](https://www.st.com/resource/en/user_manual/um1734-stm32cube-usb-device-library-stmicroelectronics.pdf#page=9)。

## 2. 从复位到电脑打开串口

### 2.1 两个句柄与四个启动步骤

`hpcd_USB_OTG_FS` 是 HAL 外设句柄，记录硬件、端点传输和 FIFO 操作所需状态。`hUsbDeviceFS` 是 USB Device 句柄，记录地址、当前配置、设备类和描述符。`USBD_LL_Init()` 用双方的 `pData` 指针把它们关联起来。因此上层能找到具体硬件，硬件中断也知道该通知哪个设备栈。

`main()` 设置时钟和基础外设，调用一次 `MX_USB_DEVICE_Init()`。打开函数会看见四个动作。

1. `USBD_Init` 把设备描述符回调表 `FS_Desc` 交给设备栈，经 `USBD_LL_Init` 初始化 PCD。
2. `USBD_RegisterClass` 注册 `USBD_CDC`。以后碰到 CDC 请求和数据端点事件，协议栈知道应该找谁。
3. `USBD_CDC_RegisterInterface` 注册 `USBD_Interface_fops_FS`。它是一张函数指针表，内含初始化、反初始化、控制、接收和发送完成回调。
4. `USBD_Start` 启动底层设备。此刻电脑还要枚举。主循环不用等待串口打开，其他任务可以继续启动。

先开板子后开电脑也要能运行。程序不会写 `while (!bsp_usb_cdc_ready()) {}`，否则一台没有连接电脑的机器人会卡在启动阶段。

### 2.2 主机选定配置后发生什么

```text
总线复位        读描述符和分配地址       选择配置 1         挂起
Default   ───→  Addressed         ───→  Configured  ───→  Suspended
                                            ↑                │
                                            └─ 从已配置态恢复 ─┘
```

主机的 `SET_CONFIGURATION(1)` 触发 CDC 类初始化。类驱动打开端点，再调用 `CDC_Init_FS()`。适配代码把 `UserRxBufferFS` 和 `UserTxBufferFS` 的地址交给类驱动，再用 `bsp_usb_cdc_attach()` 绑定一张常驻的端口表，清空队列，开始新的会话。**第一次 OUT 接收由 ST 类在 Init 回调返回后挂好**。以后每次 OUT 完成，才由本工程决定何时再次开放。

有两张容易混淆的函数表。`USBD_Interface_fops_FS` 让 ST 通知我们“收到了包”或“整笔已发完”。[`bsp_usb_cdc_port_t`](../../Self_core/Bsp/bsp_usb_cdc_if.h) 让 BSP 向适配层询问配置状态、重新开放接收、借用发送缓冲区和提交发送。后者的函数在 [usbd_cdc_if.c](../../USB_DEVICE/App/usbd_cdc_if.c) 实现。这样 BSP 源码无需引用生成文件中的全局变量，测试也能用另一张表模拟设备。

`bsp_usb_cdc_ready()` 要求设备状态为 `USBD_STATE_CONFIGURED`，并且类数据存在。它不检查主机应用是否打开端口。系统加载了驱动、端口被程序打开、业务协议已握手，是不同的进度。

### 2.3 调成 9600，为什么 USB 时钟不变

打开串口时，操作系统可以通过 EP0 发类请求。把接收到的值暂存，让主机读回来即可。若以后做 USB 转真实 UART 的桥，才需要把可支持的参数转换到对应 USART，并处理改变参数时未发完的数据。

| 请求 | 传递方式 | 本工程响应 |
| --- | --- | --- |
| `SET_LINE_CODING`，`0x20` | 7 字节数据，从主机到设备 | 校验长度后保存 |
| `GET_LINE_CODING`，`0x21` | 7 字节数据，从设备到主机 | 返回当前值，初始为 115200 8N1 |
| `SET_CONTROL_LINE_STATE`，`0x22` | 无数据阶段，取 SETUP 的 `wValue` | bit 0 是 DTR，bit 1 是 RTS，记录状态，不把 DTR 作为读写开关 |

例如 `00 C2 01 00 00 00 08` 中，前 4 个字节按小端拼出 `0x0001C200`，十进制就是 115200。最后 3 个字节分别表示 1 个停止位、无校验、8 个数据位。改为 `80 25 00 00 00 00 08` 就是 9600 8N1。代码不修改时钟树，也不动 USART1。

读 `CDC_Control_FS()` 时注意一个细节。这个版本的 ST 库在请求没有数据阶段时，把 `USBD_SetupReqTypedef` 的地址传进 `pbuf`。直接使用 `pbuf[0]` 会读到请求类型。代码先检查参数，再取结构体的 `wValue`。处理其他库时要重新核对回调约定。

## 3. 追踪电脑发来的 PING

假设主机一次给出 `50 49 4E 47 0A`。下图左边是函数调用经过的层，右边是这一层解决的问题。箭头跳过了分发函数内部的判断。

```text
电脑发起 OUT，端点 0x01
  ↓
OTG_FS_IRQHandler → HAL_PCD_IRQHandler           清除或处理硬件事件
  ↓
HAL_PCD_DataOutStageCallback → USBD_LL_DataOutStage
  ↓
USBD_CDC_DataOut                                 取得实际长度 5
  ↓
CDC_Receive_FS → bsp_usb_cdc_rx_complete         将 5 个字节复制进 RX
  ↓
arm_rx → cdc_fs_arm_rx → USBD_CDC_ReceivePacket 有完整一包的空间才继续接收
  ↓
主循环里的 read 或 app_usb_echo_process          消费数据，做业务处理
```

### 3.1 为什么回调里要复制

`UserRxBufferFS` 只有 64 字节。交还给 USB 控制器后，下一包会写到同一块内存。如果只保存 `Buf` 指针就立即重新接收，主循环将来读到的可能已经是第二包。回调按 `*Len` 复制有效部分，然后决定是否接下一包。二进制里可以有 `00`，用 `strlen` 会截断数据。把它当作以零结尾的字符串打印，还可能越过末尾。

### 3.2 环形队列只需要两个数

`head` 指向下次读取的位置，`used` 是队列已有字节数。写入位置由 `(head + used) % 1024` 算出。`used = 0` 表示空，`used = 1024` 表示满，读写指针相等也能区分这两种情况。

例如 `head = 1018`、`used = 4`，写入位置是 1022。写入 5 字节时先复制两个到下标 1022、1023，再复制三个到 0、1、2。现在 `used = 9`。读取同样可能跨越数组末端。`queue_peek` 只看数据，`queue_drop` 确认消费后才移动队头。发送需要把这两步分开。

### 3.3 满了怎么办

下一个 OUT 包可能长达 64 字节。只剩 63 字节时，即使下一包恰好只有 1 字节，驱动也无法预先知道。为了保证接下来的整包一定放得下，`arm_rx()` 暂停重新提交接收。此时硬件可以向主机回复 NAK，主机稍后再尝试。NAK 表示暂时无法接收。主机程序仍可能因自身超时退出。

| 动作 | RX 已用 | 空闲 | 端点 |
| --- | ---: | ---: | --- |
| 连续收到 16 个 64 字节包，业务一直没读 | 1024 | 0 | 暂停 |
| 业务读出 63 字节，运行一次 `process` | 961 | 63 | 仍暂停 |
| 再读 1 字节 | 960 | 64 | 等主循环重新提交 |
| 再运行一次 `process` | 960 | 64 | 可以接一个完整包 |

这是背压。接收方通过暂缓传输，让发送方降速。实验时看到电脑前几次 `write` 成功，也可能只是操作系统先缓存了字节。能否收到对应的回显，更适合判断应用有没有真正读到。

## 4. 追踪板子返回的 5 个字节

### 4.1 先入队，再发起发送，最后确认

```text
主循环写入 5 B           主循环 process                 USB 中断
write → TX 队列   ──→   查看是否空闲
                         复制到 UserTxBufferFS
                         提交给 ST，记下在途 5 B  ──→   主机发 IN，完成传输
                                                       CDC_TransmitCplt_FS
                                                       从 TX 队头移除 5 B
                                                       清零在途长度
```

`bsp_usb_cdc_write()` 成功说明驱动接管了一份副本，调用者的局部数组可以立即复用。`process()` 查看队列和 `s_in_flight`，通过 `cdc_fs_tx_buffer()` 请适配层检查 ST 的 `TxState`。只有类驱动空闲时才取得可写的缓冲区。BSP 从队头复制最多 256 字节，`cdc_fs_start_tx()` 再调用 `USBD_CDC_SetTxBuffer()` 和 `USBD_CDC_TransmitPacket()`。适配层报告提交失败时，队头不动，下一轮可以重试。

为什么还要一块静态缓冲区？ST 发送接口保留指针，返回时硬件可能还没有取完数据。这里用固定数组保持内容稳定，也把跨越环形队列末端的数据拼成一段。F4 的非 DMA FIFO 以 32 位访问，发送缓冲区长度取 4 的整数倍，尾部不足一字时仍有可读空间。线上只发送指定的有效长度。

协议栈完成一笔传输才调用 `CDC_TransmitCplt_FS`。本工程只处理数据 IN 端点的完成回调，移除 `s_in_flight` 字节。**`tx_pending` 包含在途数据**。即使它回到 0，也只能说明本地队列已经清空，若要确认电脑应用解析成功，需要定义应用层应答。

### 4.2 63、64、65 和 257 的差异

先假设 TX 原本为空，一次写入 N 字节，期间没有新数据入队。下表竖线两边是两笔 ST 提交。ZLP 是载荷长度为零的 USB 数据包，不会送给串口应用一个值为 0 的字节。

| 写入字节数 | 各次提交 | 该版本 ST CDC 的 IN 数据包载荷 | 何时释放 TX 空间 |
| ---: | --- | --- | --- |
| 5 | 5 | 5 | 短包完成后 |
| 63 | 63 | 63 | 短包完成后 |
| 64 | 64 | 64 + ZLP | ZLP 完成后 |
| 65 | 65 | 64 + 1 | 末包完成后 |
| 256 | 256 | 64 × 4 + ZLP | ZLP 完成后 |
| 257 | 256、1 | 64 × 4 + ZLP，再发 1 | 首笔释放 256，次笔释放 1 |

重点看 `USBD_CDC_DataIn()`。当本次传输的非零长度恰好整除最大包长时，它把记录的总长清零并再提交一个 ZLP。下一次完成才会清除 `TxState`、通知用户。这是当前库的策略。主机若已满足自己的请求长度，本次请求可以先结束，ZLP 需要主机继续发 IN 才能完成。业务代码不再手动补空包。

一次 `write` 不等于一次 ST 提交。两次写入 20 和 44 字节，中间没跑 `process` 时可能合为一笔 64。回显模式处理 257 字节时，每轮最多把 64 字节从 RX 搬到 TX，首笔可能只有 64。**总字节顺序有意义，某次读取的边界没有协议含义。**

## 5. 处理中断、复位和暂停

### 5.1 谁可以修改共享状态

主循环和 USB 中断都会碰到队列。例如 `used += n` 实际要读取、计算、写回。两边恰好交错，增减中的一次可能丢失。`volatile` 允许每次重新观察数值，不能让整串操作自动成为一个不可分割的动作。

本实现采用单主循环加一条 USB 中断的约定。主循环更新共享状态时，`usb_lock()` 记录并关闭 OTG_FS 这一条 IRQ，配合 `__DMB()` 保证内存访问顺序。`usb_unlock()` 仅在原来开启时恢复它。TIM14、CAN 等中断仍可运行。等待主机、格式化输出、业务计算都不应放在这个区间。

- 读取快照和提交发送都在保护区完成。`process` 开头的快速检查只用于跳过空闲轮次，进入保护区后再确认真实状态。
- [回显应用](../../Self_core/App/common/diagnostic/app_usb_echo.c)先查 `tx_free`，每轮读出至多 64 字节。TX 满时数据留在 RX。已读出但恰逢挂起时，应用暂存这一小段。恢复后重试，换会话就丢弃。每次读写都在各自的保护区中再次核对会话号。
- 公共接口检查 `__get_IPSR()`，拒绝中断调用。需要输出 1 kHz 采样时，中断只负责生成快照或写入专用队列，主循环以可承受的频率发送。
- 移植到 RTOS 后，多个任务仍可能相互抢占。应由一个 USB 服务任务独占这些接口，其他任务传递消息，或者重新设计任务之间的同步。

### 5.2 连接状态变化

| 事件 | 本地行为 | 应用如何处理 |
| --- | --- | --- |
| 刚上电，尚未选择配置 | `ready = false`，写入返回 `OFFLINE` | 继续其他工作 |
| 选择配置 1 | CDC 初始化，清空旧状态并准备第一个 OUT | 可以读写，DTR 为低也可用 |
| 主机暂时不读 | 在途数据占用 TX。空间不足时返回 `BUSY` | 下一轮再试，或按业务策略舍弃过期遥测 |
| 正常挂起再恢复 | 挂起时停止读写并保留队列。恢复到先前的配置后继续 | 不假定这是一次拔线 |
| 总线复位、取消配置或类反初始化 | 清空 RX、TX、在途、控制线和线编码状态 | 重置应用层解析器，重新建立业务会话 |
| 软件关闭 COM 口 | 可能观察到 DTR 变化，USB 配置仍可能有效 | 需要在线判定时使用带超时的应用握手或心跳 |

**为什么要看 PHY 时钟？** `HAL_PCD_SuspendCallback()` 的生成模板会门控 PHY 时钟。此工程关闭 MCU 低功耗，且没有可用的 VBUS 检测脚。在对应的用户区立即恢复 PHY 时钟，Resume 用户区也会恢复。这样既处理普通挂起再恢复，也考虑挂起后直接出现新总线复位的路径。没有配置 STOP 唤醒或远程唤醒。要做低功耗产品时需重新设计功耗、时钟恢复和 VBUS 检测，并在实物上测量。参阅 [RM0090 中的电源和时钟门控寄存器](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1328)。

## 6. 业务层怎么用

包含 `bsp_usb_cdc.h`。初始化和主循环服务已经接入。业务端在自己的主循环处理函数或驱动适配层调用 `read/write` 即可。不要通过 [私有回调头文件](../../Self_core/Bsp/bsp_usb_cdc_if.h) 模拟中断或重置队列。

| 接口 | 返回值或约定 |
| --- | --- |
| `bsp_usb_cdc_ready()` | 当前是否有可读写的配置，状态可能在下一条语句之前改变 |
| `bsp_usb_cdc_get_status()` | 同一时刻的会话号、收发队列、在途、暂停状态、DTR、RTS 和线编码 |
| `bsp_usb_cdc_read(dst, capacity)` | 读走最多 capacity 字节，返回实际数目，不附加字符串终止符。离线、空队列、无效参数和中断调用返回 0 |
| `bsp_usb_cdc_write(src, len)` | 一次 1～1024 字节，全写入或完全不写入，返回下面四种结果 |
| `bsp_usb_cdc_write_some(src, len)` | 可给出大于 1024 的剩余长度，返回本次接受的前缀字节数。下次从未写入的位置继续 |
| `bsp_usb_cdc_read_session(id, dst, capacity)` | 仅从给定的非零会话读取。会话已换或为 0 时返回 0，保留新数据 |
| `bsp_usb_cdc_write_session(id, src, len)` | 整段写入指定会话。会话失效时返回 `BSP_USB_CDC_STALE`，传入 0 返回 `INVALID` |
| `bsp_usb_cdc_process()` | 主循环每轮运行一次。必要时开放接收，最多发起一笔新发送 |

| `write` 返回值 | 本次写进去了多少 | 接下来 |
| --- | ---: | --- |
| `BSP_USB_CDC_OK` | len | 可复用原内存，不要重复写入同一批 |
| `BSP_USB_CDC_BUSY` | 0 | 保留未发送内容，在后续轮次重试。禁止忙等 |
| `BSP_USB_CDC_OFFLINE` | 0 | 检查会话状态，避免重连后发送过期内容 |
| `BSP_USB_CDC_INVALID` | 0 | 查空指针、0 长度、超过 1024 或中断上下文 |

兼容入口 `CDC_Transmit_FS()` 也接入同一队列，结果会映射成 `USBD_OK/BUSY/FAIL`。应用不应绕过队列直接设置 ST 类缓冲区，否则两条路径会争用在途指针。长日志、VOFA+ 和跨轮传输可直接看[第 5 章](05-integration.md)。

### 6.1 最小发送练习

假设你想每次产生一条新样本时报告两个字节。下面的函数只演示交给驱动的那一步，调用者应当在**有新样本或上一轮返回 BUSY** 时才调用，避免主循环不停重复同一条数据。

```c
#include "bsp_usb_cdc.h"

static bsp_usb_cdc_result_t send_sample(uint16_t sample)
{
    uint8_t bytes[2] = {(uint8_t)sample, (uint8_t)(sample >> 8)};
    return bsp_usb_cdc_write(bytes, sizeof bytes);
}
```

试着发送 `0x1200`。电脑应该收到 `00 12`。如果只看到空行，先打开十六进制显示，再检查程序有没有把二进制当 C 字符串。实际连续遥测还需要帧边界、序号和单位约定。

### 6.2 把回显实验改成 PING / PONG

这是一个**可选练习**，交付的 Echo 固件仍然逐字节原样返回。先完成[第 4 章](04-lab.md)的原始回显实验，再在自己的练习副本中操作。

1. 在 `main.c` 的 `USER CODE BEGIN 0` 与对应的 END 之间放下面的函数。工程已经包含 `bsp_usb_cdc.h`。
2. 只把 `#if BNGU_USB_CDC_ECHO` 下的 `app_usb_echo_process();` 换成 `usb_lesson_poll();`。保留后面的 `bsp_usb_cdc_process();`，继续使用独立实验构建目录。
3. 发送 `PING` 加 LF，预期 `PONG` 加 LF。关掉串口助手的本地回显，发送换行选择 LF。练习使用精确匹配，`PING\r\n` 会被忽略。

<!-- usb-host-example -->
```c
#if BNGU_USB_CDC_ECHO
static void usb_lesson_poll(void)
{
    static const uint8_t question[] = "PING";
    static const uint8_t answer[] = "PONG\n";
    static size_t matched;
    static bool discard;
    static bool reply_due;
    static uint32_t session_id;

    bsp_usb_cdc_status_t s = bsp_usb_cdc_get_status();
    if (s.session_id != session_id) {
        session_id = s.session_id;
        matched = 0;
        discard = false;
        reply_due = false;
    }
    if (!s.ready) {
        return;
    }
    if (reply_due) {
        bsp_usb_cdc_result_t r = bsp_usb_cdc_write_session(session_id, answer, sizeof answer - 1U);
        reply_due = (r == BSP_USB_CDC_BUSY || r == BSP_USB_CDC_OFFLINE);
        return;
    }

    uint8_t ch;
    if (bsp_usb_cdc_read_session(session_id, &ch, 1) != 1U) {
        return;
    }
    if (ch == '\n') {
        reply_due = !discard && matched == sizeof question - 1U;
        discard = false;
        matched = 0;
    } else if (!discard) {
        if (matched < sizeof question - 1U && ch == question[matched]) {
            ++matched;
        } else {
            discard = true;
        }
    }
}
#endif
```

这个练习每轮只取 1 个字节，故意把分包问题放大。`matched` 跨越循环保留匹配进度，遇到错误就忽略到下个换行，所以 `XPING\n` 和超长行都不会得到回答。`reply_due` 表示已经识别出一行。发送队列忙时保留待答状态，下轮重试。`sizeof answer - 1U` 去掉 C 字符串末尾的零，同时保留 LF。

试着先发 `PI`，过一秒再发 `NG\nPING\n`。预期得到两行 `PONG`。再发 `PINGS\nPING\n`，只应收到一行。最后先发 `PI`，让设备重新枚举后只发 `NG\n`，此时没有回复。即便主循环错过了离线的那一刻，新的 `session_id` 仍能使半行作废。单纯关闭再打开电脑串口可能沿用同一配置，要求按应用连接隔离时还应做业务握手。练习结束后换回 `app_usb_echo_process()` 并重新编译，才能再跑逐字节回显脚本。

## 7. 下次从零写驱动的顺序

1. 先写出主机、设备、速率、供电和数据方向。用原理图确认收发器、时钟和检测脚。
2. 先让 EP0 工作。能读取设备与配置描述符，再检查操作系统有没有选对驱动。此时不用接业务。
3. 做单向 OUT。每包只拷贝实际长度。先试 1、63、64、65 字节，检查重新提交接收的时机。
4. 做单向 IN。保留缓冲区到完成回调。试整数倍包长、主机暂停读取和 TX 满。
5. 组合成回显。随机改变读写块大小，验证字节顺序、环形回绕、挂起、复位和重新配置。
6. 最后再加应用协议。规定长度上限、字节序、校验、超时和重连行为。测量真实的控制任务时延和队列峰值，再决定缓冲区和上报频率。

## 8. 读源码时随手查

| 缩写 | 英文 | 在这个工程里怎样理解 |
| --- | --- | --- |
| FS / HS | Full Speed / High Speed | USB 全速与高速。本工程只用 FS |
| PHY | Physical Layer | 把数字位和 D+/D− 电气信号互相转换的收发器 |
| PCD | Peripheral Controller Driver | HAL 中负责 USB 设备控制器的驱动 |
| USBD / LL | USB Device / Low Layer | ST 设备协议栈及其与硬件适配的底层接口 |
| CDC / ACM | Communications Device Class / Abstract Control Model | 让主机能够用串口的方式访问设备 |
| EP / MPS | Endpoint / Maximum Packet Size | 一个逻辑收发位置，以及它单包最多能带的字节数 |
| IN / OUT | 相对于主机的方向 | IN 时板子发，OUT 时板子收 |
| FIFO | First In, First Out | 按先后顺序读取。硬件 FIFO 和软件队列占用不同的存储空间 |
| DTR / RTS | Data Terminal Ready / Request To Send | 软件可设置的串口控制状态。这里用两个比特保存 |
| ZLP | Zero Length Packet | 有包头和校验、载荷为零的包。应用数据长度不增加 |
| DFU | Device Firmware Upgrade | 本板可由系统存储器提供的固件下载功能 |

**自测**。主机已打开串口，`tx_pending` 一直是 64，`s_in_flight` 也是 64。能直接断言“最后 64 字节没有到电脑”吗？

不能。主机可能已经取完这 64 字节，正在等待下一次 IN 把 ZLP 取走。也可能还没有读这批数据。先看主机是否持续读、类驱动走到了哪次完成事件，再做判断。

[回到导读](README.md) · [上一章，电路与 CubeMX](02-board-and-cubemx.md) · [下一章，上板和排错](04-lab.md)
