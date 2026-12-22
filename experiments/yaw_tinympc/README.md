# 哨兵双 yaw 的 TinyMPC 离线对照

本目录是独立的主机程序，使用 [TinyMPC 1.0.0](https://pypi.org/project/tinympc/1.0.0/) 的 C++ 求解器。固件的 CMake 和 Keil 工程均不引用它。试验只用于计算和对比，不输出实机增益，也不访问串口或 CAN。

## 复现

从仓库根目录运行，使用主机 C/C++17 编译器、CMake 3.24+ 和 Ninja。已验证 MinGW GCC 13.1。首次配置会下载并校验源码包。已有解包目录时，可在配置命令末尾加上 `"-DFETCHCONTENT_SOURCE_DIR_TINYMPC_SRC=$PWD/build/tinympc-1.0.0"` 以离线运行。

```powershell
cmake -S experiments/yaw_tinympc -B build/yaw-tinympc -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/yaw-tinympc
ctest --test-dir build/yaw-tinympc --output-on-failure
build/yaw-tinympc/yaw_bench.exe | Tee-Object -FilePath build/yaw-tinympc/results.csv
```

## 试验条件

- 从 `app_sentry_yaw_eso_config.h` 读取 1 ms 模型的四状态子系统，忽略扰动状态。状态依次为视线角误差、小 yaw 相对角、大 yaw 角速度和小 yaw 相对角速度。假设目标阶跃后静止，使用理想状态反馈。模型来自 session04 试用参数，辨识质量未通过。没有仿真摩擦、传感器延迟、CAN 丢包、负载变化和底盘运动。
- 对照组使用 `app_sentry_yaw_lq_trial_config.h` 的 K，分别以 1 kHz 和 200 Hz 更新。TinyMPC 每 5 ms 更新一次，两路输出在更新之间保持。每 1 ms 对各组应用相同的 35° 至 45° 向外指令衰减、速度制动和 ±16384 CAN 指令限幅。这些常数按当前配置写入，固件修改后需同步复核。
- TinyMPC 采用 21 个状态节点、20 个控制区间，预测 100 ms。按 5 步零阶保持合并模型。使用 Cholesky 分解转换坐标，使对角代价保留 LQR 的完整单步 Q 和 R。终端代价由求解器生成。预测中对小 yaw 加 ±45° 约束，对输入加幅值约束，未在预测模型里复刻软限位制动。
- 固定 rho 为 1，归一化原始和对偶残差阈值均为 0.001。每组初始求解器独立，组内复用上一次的求解状态。未收敛或指令非有限时该次采用 LQR。每组运行 2 秒，记录视线角误差均方根、最大绝对小 yaw 角、两路中最大的绝对 CAN 指令及迭代统计。回退也计入误差和峰值。

## 本次结果

| 初始条件 | 1 kHz LQR 误差 | 200 Hz LQR 误差 | 200 Hz TinyMPC 误差，最多 20 次迭代 | 回退次数 / 400 |
|---|---:|---:|---:|---:|
| 居中，10° 阶跃 | 2.647° | 2.632° | 2.546° | 0 |
| 居中，60° 阶跃 | 15.925° | 15.841° | 15.476° | 1 |
| 居中，90° 阶跃 | 24.334° | 24.247° | 24.017° | 1 |
| 小 yaw 44°、向外 2 rad/s，30° 阶跃 | 8.027° | 8.019° | 8.096° | 28 |

10° 阶跃时峰值指令从 3765 增至 5156。90° 阶跃时，迭代上限 5、20、40 分别出现 31、1、0 次回退。最后一组在三种预算下均出现 28 次回退，峰值约 46.40°，1 kHz LQR 也达到 46.41°。这组数据无法证明满足行程约束。当前状态也受求解器约束，一旦已经越界就无法满足首节点约束。应单独验证提前制动和越界恢复策略。

CTest 检查数值、零输入平衡、指令幅值和求解次数，越界工况保留用于诊断。通过测试不代表可上车。主机版使用双精度和动态分配。上板前需要验证单精度、静态内存用量、最坏执行时间和失效处理。不要从主机运行时间推算 STM32F407 控制频率。
