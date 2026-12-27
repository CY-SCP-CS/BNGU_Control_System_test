# 05 把 USB 接到自己的业务里

如果你只想先看到一条消息，先用第 1 节的短帧。准备做调参、采样或上位机协议时，再按表选接口。下面的例子各自独立，**常规固件不会自动启用它们**。

| 想解决的问题 | 选哪个入口 | 空间不足、掉线时怎么办 |
| --- | --- | --- |
| 发一行提示，或者一帧二进制 | `write` | 要么整段入队，要么完全没写。保留重要数据，下一轮重试 |
| 发几千字节的连续日志 | `write_some` | 用实际接受长度推进偏移，只重试尾部 |
| 电脑发命令，板子回结果 | `get_status`、`read_session`、`write_session` | 挂起保留进度，换会话时丢弃旧半帧和旧回复 |
| 导出一段只属于本次连接的数据 | `tx_free` 和 `write_session` | 每次最多写入可用空间，重连后终止旧传输 |
| 用 VOFA+ 画曲线 | `drv_vofa_pack_n` 和 `write` | 保持整帧。允许丢样时优先发送较新的样本 |
| 1 kHz 中断、多个任务都想发 | 单个主循环或服务任务负责 USB | 中断交快照，其他任务发消息，由一个地方决定优先级 |

表中省略了公共函数前缀 `bsp_usb_cdc_`。定义、参数和返回值见[公共头文件](../../Self_core/Bsp/bsp_usb_cdc.h)。[主机测试](../../tests/usb/host/run.py)会直接编译本章标记的代码与[第 3 章](03-driver.md)的 PING 练习，并用工程内的 ST 协议栈验证结果。

## 1. 最短路径，发送一行文本

在自己的前台处理函数中包含 `bsp_usb_cdc.h`。下面的函数每调用一次就尝试排入一行。在出现新事件时调用，例如按键松开、参数保存完成。不要在主循环中无条件重复调用。

<!-- usb-host-example -->
```c
#include "bsp_usb_cdc.h"

static bsp_usb_cdc_result_t send_greeting(void)
{
    static const uint8_t message[] = "BNGU ready\r\n";
    return bsp_usb_cdc_write(message, sizeof(message) - 1U);
}
```

`sizeof(message) - 1U` 去掉末尾的 C 字符串终止符，电脑应收到 12 个字节，结尾是 `0D 0A`。如果改成 `uint8_t packet[] = {0x41, 0x00, 0x42};`，应传 `sizeof(packet)`，三个字节全都需要发送。

- 返回 `OK` 后，原数组可以复用。收到 `BUSY` 时，如果这条消息重要，保存“还有一条消息没发送”的标志，下一轮再试。
- 返回 `OFFLINE` 时，继续执行其他任务。决定是否等待下一位主机，要看消息是否仍然适用。
- 不能在 `while` 中反复等待 `OK`。同一主循环还要调用 `bsp_usb_cdc_process()` 才能推进发送。
- 如果第一条提示必须被上位机看见，让上位机先发一条握手请求，再由板子应答。刚枚举成功时，串口助手可能还没打开。

[main.c](../../Core/Src/main.c) 已负责一次性初始化与每轮服务。想从主循环调用自己的模块，常规固件可把调用放在 `app_control_process()` 的前台路径。做独立实验时，可在 `USER CODE BEGIN 3` 中把 `app_usb_echo_process()` 暂时换成实验入口，保留后面的 `bsp_usb_cdc_process()`。两种做法都不需要自行调用 `USBD_CDC_TransmitPacket()`。

## 2. 发送 8197 字节，怎样知道下一轮从哪里开始

假设已有一段完整的调试记录，数组在拷贝完成前保持有效。为控制单轮占用，示例每次至多尝试拷贝 256 字节。这个上限由应用自己决定，`write_some` 本身允许传入更大的剩余长度。

<!-- usb-host-example -->
```c
#include "bsp_usb_cdc.h"

static size_t log_step(const uint8_t *data, size_t total, size_t offset)
{
    if (data == NULL || offset >= total) {
        return offset;
    }
    size_t count = total - offset;
    if (count > 256U) {
        count = 256U;
    }
    return offset + bsp_usb_cdc_write_some(data + offset, count);
}
```

调用者从 `offset = 0` 开始，每轮执行一次 `offset = log_step(data, total, offset)`。例如本轮想写 256 字节，TX 只剩 5 字节，返回的新偏移只增加 5。下一轮如果队列仍满，偏移不动。`offset == total` 表示最后一段已经入队。若发送期间丢失 USB 配置，驱动会清空本地队列，上层的偏移量不会自动倒退。

假设记录的前 1019 字节已经排入原本空闲的 TX，主机随后才开始读取。按下面四步手算一次。表中只统计当前这条记录。

| 动作 | TX 已用 | 本次新增入队 | 下一次从哪个下标开始 |
| --- | ---: | ---: | ---: |
| 从下标 1019 再试写 256 字节 | 1024 | 5 | 1024 |
| 传输还没完成，继续尝试 | 1024 | 0 | 1024 |
| 一笔 256 字节和结尾的零长度包都完成 | 768 | 0 | 1024 |
| 再运行一次 `log_step` | 1024 | 256 | 1280 |

如果误用“尝试长度”更新偏移，第一轮会跳到 1275，丢掉 251 字节。如果每轮都从 `data` 开头重试，电脑会不断收到重复的前缀。

这种写法适合允许中断的调试输出。需要在一次连接内完整导出时，按下一节绑定会话。悬空的局部数组指针、正在被采样中断改写的数组、尚未完成的 DMA 缓冲区，都不能直接交给跨多轮运行的发送函数。

## 3. 让一个请求和它的回复属于同一条连接

把一次有效的 USB 配置看作一次会话。初始没有配置时 `session_id == 0`。类初始化会分配新的非零编号。正常挂起期间仍保留原编号，但 `ready == false`。取消配置、复位或断开触发类反初始化后，原编号失效。这个计数器只在本次 MCU 运行中有效，回绕时会跳过 0。它不能标识电脑身份，也不能代替业务握手。

接收命令时先保存会话号。用 `read_session` 读数据，解析器只拼同一个编号的字节。准备好应答以后，用原编号调用 `write_session`。这样即使复位恰好发生在最后一次检查和真正复制之间，驱动也能在临界区内拒绝旧回复。完整的按行解析见[第 3 章的 PING 练习](03-driver.md)。

下面的例子用于按请求导出较大的数组，调用者保存请求的非零会话号和初始值为 0 的偏移。返回 `OK` 代表这一步成功，用 `*offset == total` 判断是否全部入队。

<!-- usb-host-example -->
```c
#include "bsp_usb_cdc.h"

static bsp_usb_cdc_result_t export_step(uint32_t id, const uint8_t *data, size_t total, size_t *offset)
{
    if (id == 0U || data == NULL || offset == NULL || *offset > total) {
        return BSP_USB_CDC_INVALID;
    }
    bsp_usb_cdc_status_t s = bsp_usb_cdc_get_status();
    if (s.session_id != id) {
        return BSP_USB_CDC_STALE;
    }
    if (!s.ready) {
        return BSP_USB_CDC_OFFLINE;
    }
    if (*offset == total) {
        return BSP_USB_CDC_OK;
    }
    if (s.tx_free == 0U) {
        return BSP_USB_CDC_BUSY;
    }
    size_t count = total - *offset;
    if (count > s.tx_free) {
        count = s.tx_free;
    }
    bsp_usb_cdc_result_t result = bsp_usb_cdc_write_session(id, data + *offset, count);
    if (result == BSP_USB_CDC_OK) {
        *offset += count;
    }
    return result;
}
```

`BUSY` 和同一会话的 `OFFLINE` 可以延后再试。`STALE` 说明旧请求所处的配置已经结束，取消这次导出，让上位机重新请求。可靠导出还应规定总长度、序号、校验、超时和主机确认。只有收到主机应用的确认，才能判断对方已经完整处理了数据。

## 4. 用 USB 发送已有的 VOFA+ 数据

项目的 [drv_vofa_pack_n()](../../Self_core/Drv/Drv_vofa/drv_vofa.c) 负责把浮点数和帧尾拼成 JustFloat 帧。原来的 [drv_vofa_port_send_n()](../../Self_core/Drv/Drv_vofa/drv_vofa_port.c) 使用 USART1。要在独立实验中通过虚拟串口发送，可以复用打包函数，再选择 USB 发送入口。

<!-- usb-host-example -->
```c
#include "bsp_usb_cdc.h"
#include "drv_vofa.h"

static bsp_usb_cdc_result_t send_vofa_usb(const float *channels, size_t count)
{
    uint8_t frame[DRV_VOFA_MAX_CHANNEL_COUNT * sizeof(float) + DRV_VOFA_TAIL_SIZE];
    if (drv_vofa_pack_n(channels, count, frame, sizeof(frame)) != DRV_VOFA_OK) {
        return BSP_USB_CDC_INVALID;
    }
    return bsp_usb_cdc_write(frame, count * sizeof(float) + DRV_VOFA_TAIL_SIZE);
}
```

用 `float v[] = {1.0f, -2.0f};` 调用 `send_vofa_usb(v, 2U)`，上位机应收到 `00 00 80 3F 00 00 00 C0 00 00 80 7F`。在 VOFA+ 中选择本板对应的虚拟串口和 JustFloat。这个例子的局部帧可以安全返回，因为 `write` 成功前就复制了数据。

9 通道帧占 `9 × 4 + 4 = 40` 字节。按 200 Hz 上报，每秒产生 8000 字节。TX 一开始为空且电脑完全停止读取时，只能排入 25 个完整帧，约 125 ms 的样本。这是队列容量推算，实际吞吐和时延需要上板测量。若更重视曲线新鲜度，可以在 `BUSY` 时丢掉当前样本、累计丢样计数，下一次只发送最新样本。已排队的旧帧仍会按顺序发送。

| 通道数 | 每帧字节数 | 200 Hz 每秒数据量 | 空队列可放的完整帧 |
| ---: | ---: | ---: | ---: |
| 2 | 12 | 2400 B | 85 |
| 9 | 40 | 8000 B | 25 |
| 15 | 64 | 12800 B | 16 |
| 16 | 68 | 13600 B | 15 |

**把 15 通道和 16 通道放在一起看。** 前者刚好一个全速包，后者多 4 字节。试着在 PC 端按 11 字节一组读取，看看一次读取得到的是半个浮点数、半帧，还是跨帧的数据。接收程序要自己缓存尚未解析的尾部，不能按一次串口读取划分通道。

## 5. 中断、RTOS 和多路业务如何共存

**1 kHz 中断采样。** 在控制中断中生成一份有界快照或投递消息，主循环按目标频率取一份一致的副本，打包并调用发送函数。只关 OTG_FS 无法保护控制中断正在写入的结构体。使用工程已有的同步机制，或用只覆盖快照复制的短临界区。把格式化、协议解析、USB 发送都留在临界区外。不要把 `volatile` 当作整帧同步机制。

**RTOS。** 由一个任务持有接收解析器、待回复队列和 `process()`。其他任务通过消息队列交付拥有明确生命周期的数据。即使多个任务都在普通线程态，`__get_IPSR()` 也不能区分它们，不能靠中断上下文检查解决多任务互斥。队列满时由各业务选择重试、覆盖最新值或丢弃。

**命令和遥测共用一条 CDC。** 只留一个读者，由它按协议把完整帧交给不同模块。发送时先排应答，再排遥测。若一条应答最长 64 字节，发送遥测前可以要求 `tx_free >= 遥测帧长 + 64`。这只能预留空间，已经入队的数据仍按先后顺序发送。不能将任意文本日志直接插进 JustFloat 这样的二进制数据流。需要在同一条连接里传多类内容时，双方先约定统一的帧格式与消息类型。

## 6. 调试器里先看哪几个字段

| 看到的快照 | 初步判断 | 下一步 |
| --- | --- | --- |
| `ready == false` 且 `session_id == 0` | 当前未配置 | 检查枚举、总线复位与配置请求 |
| `ready == false` 且会话号仍在 | 已有配置暂时不可用 | 检查挂起与恢复，不把 DTR 当作插线检测 |
| `tx_pending > 0`，`tx_in_flight == 0` | 有数据排队，本轮尚未提交 | 检查主循环是否调用 `process`，适配层是否仍忙 |
| `tx_in_flight == 64`，电脑看见了数据 | 可能还在等零长度包完成 | 让主机继续读取，检查 IN 完成回调 |
| `rx_paused` 且 `rx_available > 960` | 放不下下一个最大 64 字节包 | 消费 RX 后继续运行 `process` |
| `rx_paused` 且 `rx_available <= 960` | 空间已够，等待重挂或上次重挂失败 | 检查 `process`、设备状态和 `cdc_fs_arm_rx` |

正常线程态下，`tx_pending + tx_free == 1024`，并且 `tx_in_flight <= tx_pending`。在中断里调用 `get_status()` 会得到全零，不能用那份数据诊断真实连接。快照只能反映取样时刻，执行真正的读写时仍要检查返回值。

### 已经用过上一版时怎么迁移

原有 `read`、`write`、`ready`、`get_status` 和 `process` 的调用方式保留。状态结构体增加了字段，更新源文件后应完整重建，线上协议请逐字段编码，避免直接发送内存结构。以前手动调用回显自测入口的代码，改用 [app_usb_echo_process()](../../Self_core/App/common/diagnostic/app_usb_echo.c)。仓库里的 `main.c` 已完成这一步。`BNGU_USB_CDC_ECHO` 由构建目标设置，普通业务模块无需定义它。

[返回教程导读](README.md) · [回看驱动原理](03-driver.md) · [编译与上板实验](04-lab.md)
