# 哨兵双 yaw 的 TinyMPC 外环与离线验证

## 固件配置

在 [sentry_yaw_control_cfg.h](../../Self_core/Config/sentry/sentry_yaw_control_cfg.h) 修改宏，或使用编译器预定义覆盖。默认仍是 1 kHz LQR、ESO 仅观测、KF 和 TinyMPC 关闭。新模块只对哨兵云台生效。

| 宏 | 可选值 | 作用 |
|---|---|---|
| `SENTRY_YAW_ALGORITHM` | `SENTRY_YAW_ALGO_PID`、`SENTRY_YAW_ALGO_LQR`、`SENTRY_YAW_ALGO_LQI` | 保留原内环选择 |
| `SENTRY_YAW_KF_MODE` | `SENTRY_YAW_OFF`、`SENTRY_YAW_OBSERVE`、`SENTRY_YAW_APPLY` | LQR 或 LQI 的运动学状态估计 |
| `SENTRY_YAW_TINYMPC_MODE` | 同上 | 只配合 LQR 使用，规划两路角度参考偏移 |
| `SENTRY_YAW_TINYMPC_HZ` | 100、200 | 默认 100 Hz，分别使用 10、20 个控制区间 |
| `SENTRY_YAW_TINYMPC_MAX_ITER` | 1 至 100 | 默认 20，超时仍丢弃 |
| `SENTRY_YAW_ESO_MODE` | `SENTRY_YAW_ESO_OFF`、`SENTRY_YAW_ESO_OBSERVE`、`SENTRY_YAW_ESO_COMPENSATE` | 保留原扰动观测和补偿逻辑，补偿要求 LQR 或 LQI |

首次联调可保留默认内环和 ESO 设置，将两个新模块设为仅观测。仅观测会占用算力，算法不写控制输入。确认估计误差和时间余量后，可以分别改为 `SENTRY_YAW_APPLY`。开启辨识前按原规则选择 PID、关闭 ESO，同时关闭 KF 和 TinyMPC。

```c
#define SENTRY_YAW_KF_MODE       SENTRY_YAW_OBSERVE
#define SENTRY_YAW_TINYMPC_MODE  SENTRY_YAW_OBSERVE
#define SENTRY_YAW_TINYMPC_HZ    100
```

## 文件职责与时序

固件位于 [Self_core/App/sentry/gimbal](../../Self_core/App/sentry/gimbal)。固件只编译 C 代码，使用单精度和静态工作区。主机端使用 [TinyMPC 1.0.0](https://pypi.org/project/tinympc/1.0.0/) 的 C++ 求解器生成缓存并验证数值。

| 文件 | 职责 |
|---|---|
| `app_sentry_gimbal.c/.h` | 统一复位和状态构造，保留原 LQR/LQI、ESO、软限位、限流及 CAN 发送顺序 |
| `app_sentry_yaw_kf.c/.h` | 分别对视线、小关节的角度和速度进行两状态 KF 更新。角度创新按最短路径计算，异常后退回测量值。噪声方差为试用值 |
| `app_sentry_yaw_mpc.c/.h` | 在 1 kHz 中断提交状态、读取上次参考。请求被覆盖、超时、求解失败或目标突变时撤销旧解 |
| `app_sentry_yaw_mpc_solver.h` | 固定维数的 TinyMPC 盒约束 ADMM 单步实现。只做数值运算，固件和主机测试共用 |
| `app_sentry_yaw_mpc_cache.h` | 只读常量，由本目录的 `generate_outer.cpp` 生成 |
| `app_sentry_yaw_eso.c/.h` | 独立读取原始状态和实际发送结果，不把 KF 估计重复送入 ESO |
| `App/common/system/app_control.c` | 主循环在磁力计轮询后每次最多执行一次迭代，计算可被 TIM14 中断抢占 |

内环状态为视线角误差、小 yaw 关节角、大 yaw 对地速度减目标速度前馈、小 yaw 关节速度。外环只从前两项减去参考偏移，分别限于 ±0.12 rad、±0.10 rad。预测按每毫秒的 `u = -K e + K[:,0:2] delta` 合并到外环周期，按当前目标速度作匀速预测。速度坐标乘 0.1 后使用 Q 对角线 [8,4,1,1]、R 对角线 [2,2]、rho=1。每次新请求冷启动，收敛后取首个偏移，在下一次 1 kHz 更新时使用。增益或速度前馈与缓存不匹配时拒绝接入。

当前预测模型只覆盖名义 LQR 闭环，假设小 yaw 在 ±40° 内。达到规划边界时退回原内环。真实的电流饱和、35° 起的软限位制动、ESO 补偿、时延与摩擦均未加入预测。外环不保证实机行程或电流约束。原始测量仍用于机械保护，原电流限制继续生效。模型来自未通过辨识质量检查的试用数据。

## 调试与复核

- 查看 `app_sentry_gimbal_debug.yaw_kf` 中的 `sight`、`joint`、`ready`、`fault`，对照 IMU 和编码器反馈。
- 查看 `app_sentry_gimbal_debug.yaw_mpc`。仅 `valid` 有效时使用 `offset`，`applied` 表示已用于本拍。检查 `model_mismatch`、`iterations`、`solved`、`failed`、`expired`。后两项分别统计按时未收敛和超期。复位使旧请求失效，保留累计计数。
- `elapsed_us` 和 `peak_us` 表示 TIM2 采样到后台结束的时间，包含中断抢占。主循环未完成就被下次请求覆盖时仅增加 `expired`。两项耗时不能直接换算为 CPU 占用率。上板需同时测量 1 kHz 任务最坏耗时、调度抖动和丢帧情况。
- `test_outer.cpp` 比较 1 ms 内环与合并后的预测，并逐节点核对官方双精度求解结果。`test_runtime.c` 检查 KF 回绕及异常恢复、请求取消、超期、观测隔离和名义闭环。单元测试使用模拟时钟。

修改名义模型或 LQR 后，先检查本目录 `config.c` 引用的配置与固件一致，然后重新生成缓存。以下命令使用下节配置好的主机构建目录。

```powershell
cmake --build build/yaw-tinympc --target yaw_outer_cache
$cache = build/yaw-tinympc/yaw_outer_cache.exe
if ($LASTEXITCODE -ne 0) { throw "cache generation failed" }
$cache | Set-Content -Encoding ascii Self_core/App/sentry/gimbal/app_sentry_yaw_mpc_cache.h
cmake --build build/yaw-tinympc
ctest --test-dir build/yaw-tinympc --output-on-failure
```

## 历史对照试验（直接优化电流）

以下 `yaw_bench` 和调度回放评估直接优化电流的方案。该方案与固件的 LQR 参考规划器使用不同模型和迭代策略，其误差、迭代次数和时间预算不能作为固件的实测结果。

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

## CPU 调度仿真

在完成上面的编译后执行以下 PowerShell 命令。Python 只使用标准库。

```powershell
build/yaw-tinympc/yaw_bench.exe --trace | Set-Content -Encoding ascii build/yaw-tinympc/trace.csv
python experiments/yaw_tinympc/test_schedule.py
python experiments/yaw_tinympc/schedule.py build/yaw-tinympc/trace.csv | Set-Content -Encoding ascii build/yaw-tinympc/schedule.csv
```

`--trace` 在 7 个工况下各运行 2 秒，记录每次实际迭代数和收敛标志。100 Hz 和 200 Hz 分别按 10 ms 和 5 ms 重算模型，均用 20 个控制区间及最多 20 次迭代。因此预测时域分别为 200 ms 和 100 ms。两组的用途是测试调度负载，不能据此比较相同预测时域的控制效果。

调度回放假设每毫秒高优先级任务先占用 `--base-us` 微秒，每第 5 个节拍再用 `--burst-us` 微秒。剩余时间全部给可抢占的 TinyMPC。默认基本负载 380、580、780 μs，额外开销 100 μs，对应 40%、60%、80% 的平均占用。单次 CPU 需求为 `--fixed-us` 加迭代次数乘以 `--iter-us`，默认固定开销 50 μs，单次迭代扫描 50、100、150 μs。所有时间均为假设，实测后可用同名参数覆盖。若拿到 168 MHz 下的 DWT 周期数，除以 168 即为微秒，注意避免重复计算抢占时间。

每个求解周期开始时释放任务，恰好在下次释放前完成算按时。超时丢弃，记入 `late`，不积压。按时但无有效解记入 `unsolved_on_time`。两列互斥。`full_budget_iter_limit_us` 是允许跑满迭代上限的单次平均迭代耗时上界，未留抖动余量。若固定开销已经超过剩余预算，该值为负。负载 60%、固定 50 μs、每次迭代 100 μs 时，100 Hz 有 0/1400 次超时和 15 次按时无解，200 Hz 有 32/2800 次超时，其中 28 次来自 44° 向外运动工况。

这是固定轨迹回放，调度延迟和丢弃不会反馈到下一步的云台状态或求解器热启动。没有模拟不可抢占区间、随机中断突发、真实存储器等待或固件内存分配。该试验用于确定上板测量目标，无法保证硬实时性或闭环稳定性。
