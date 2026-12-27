# 哨兵底盘功率 VOFA 采样

这版固件上电后自动从 C 板 4 针 UART 发送数据。手册 PDF 第 12–13 页说明该口对应 STM32 USART1，外壳丝印为 UART2。按板端手册线序，Pin 2 TXD 接 USB-TTL 的 RX，Pin 3 GND 共地。只采集时接这两根线即可。

VOFA+ 使用对应 COM 口、115200、8N1、JustFloat，关闭流控。发送 15 个 float，标称 50 Hz，共 64 字节一帧。正常驱动、静止和急停都采样。电机反馈断开后，已收到过的数据可能保留，采集时确认反馈正常。

| 通道（从 0 开始） | 数据 |
|---|---|
| CH0–CH3 | 转矩电流反馈原始值，依次为右后驱动、左前驱动、左前转向、右后转向 |
| CH4–CH7 | 同顺序的转子 RPM |
| CH8 | CAN 0x212 原始实测功率，W |
| CH9 | 模型总估算功率，W，含静态项 |
| CH10 / CH11 | 驱动 / 转向功率增量估算，W |
| CH12 | 控制循环经过时间，s。看相邻差值可识别遥测跳帧 |
| CH13 | 累计通过检查的功率计报文数。0 表示还没有有效读数，重复表示沿用上一条报文 |
| CH14 | 四台电机反馈是否都已收到过，1 表示齐全 |

建议先同图叠加 CH8 和 CH9，再单独画电流和 RPM。导出拟合数据时保留全部 15 列。先看 CH13 是否增长、CH14 是否为 1。CH8 与模型比较前要核对功率计测量支路。CH12 是基于 1 kHz 控制周期的时间，CH13 标注报文更新，正式分析仍需考虑不同传感器的到达延迟。模型系数和反馈电流换算是未标定初值。

## 清理

此次功率采样替换原来的轮速偏航 VOFA 通道。删除时移除 app_sentry_chassis.c 中 01_INCLUDE 至 06_METER_SNAPSHOT 的全部 TEMP_CHASSIS_VOFA 标记区，删除 app_sentry_chassis_vofa_debug.h、test_chassis_vofa_debug.c、run_vofa_debug_tests.ps1、此说明，并移除 run_tests.ps1 和 run_power_model_tests.ps1 中临时禁用遥测的编译选项。共有 VOFA 驱动继续服务其他模块。它新增的 drv_vofa_pack_n / drv_vofa_port_send_n 也可以在确认无其他调用后一起还原。功率估算及其测试保留。
