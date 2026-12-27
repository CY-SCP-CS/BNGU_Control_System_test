# 按车组和板型编译固件

在仓库根目录运行 `cmake --list-presets`。每个目标都有 Debug 和 Release 两种预设，配置和构建使用同名预设。

| 构建目标 | Debug 预设 | Release 预设 | CURRENT_BOARD | CURRENT_ROBOT |
|---|---|---|---:|---:|
| SENTRY_Chassis | SENTRY_Chassis_Debug | SENTRY_Chassis_Release | 0 | 2 |
| SENTRY_Gimbal | SENTRY_Gimbal_Debug | SENTRY_Gimbal_Release | 1 | 2 |
| ARMORED_Chassis | ARMORED_Chassis_Debug | ARMORED_Chassis_Release | 0 | 0 |
| ARMORED_Gimbal（仅 CMake） | ARMORED_Gimbal_Debug | ARMORED_Gimbal_Release | 1 | 0 |
| NAVIGATION_Chassis | NAVIGATION_Chassis_Debug | NAVIGATION_Chassis_Release | 0 | 3 |

例如，构建哨兵底盘调试固件时执行以下命令。

```sh
cmake --preset SENTRY_Chassis_Debug
cmake --build --preset SENTRY_Chassis_Debug
```

产物位于 `build/SENTRY_Chassis_Debug/BNGU_Control_System.elf`。其他预设各自使用 `build/<预设名>/`，烧录前核对目录和配置日志里的板型、车组。

- CLion 中重新加载 CMake 项目，在 CMake 设置里启用需要的预设，然后切换对应的 Profile。可执行目标仍为 `BNGU_Control_System`。
- VS Code 使用 CMake Tools 的 `CMake: Select Configure Preset`，再选择对应的 Build Preset。
- 通用 `Debug` 和 `Release` 仅供预设继承。命令行自行配置构建目录时须传入 `-DBNGU_TARGET=SENTRY_Gimbal` 等有效目标。不要通过额外编译参数重复定义两个宏。
- 配置输出中的 `BNGU target` 和对应目录的 `CMakeCache.txt` 记录实际选择。STM32 扩展生成的 `.clangd` 仅用于本机索引。若编辑器高亮与构建不一致，检查 `CompilationDatabase` 是否指向当前的 `build/<预设名>`，并核对 C/C++ 扩展使用的 `compile_commands.json`。

## 配置文件

应用通过 `Self_core/project_cfg.h` 读取当前目标。切换车组或板型时只切换预设或 Keil Target，无需改源码。

| Self_core/Config 下的文件 | 职责 |
|---|---|
| `board_cfg.h`、`robot_cfg.h` | 定义编号并检查构建传入的宏，装甲车沿用 `ROBOT_HERO` |
| `algorithm_cfg.h` | 共用姿态算法选择 |
| `remote_cfg.h` | 按板型和车组选择 DBUS 摇杆、滚轮、开关映射 |
| `sentry/sentry_cfg.h` | 哨兵通信测试开关，并引入下列两份 yaw 配置 |
| `sentry/sentry_yaw_control_cfg.h` | 常规控制与观测器选项 |
| `sentry/sentry_yaw_experiment_cfg.h` | 辨识与实验选项 |
| `armored/armored_cfg.h`、`navigation/navigation_cfg.h` | 对应车组的电机和底盘参数 |

独立配置可用 `"-DBNGU_REMOTE_PROFILE=armored/armored_remote_wheel.h"` 沿用装甲车云台默认操作并改用滚轮伸缩，或用 `"-DBNGU_REMOTE_PROFILE=sentry/sentry_remote_no_wheel.h"` 选择哨兵云台无滚轮方案。路径相对 `Self_core/Config`。请使用单独的构建目录，并核对 `BNGU remote profile` 配置日志。[使用文档第 6 节](../docs/USAGE.md#6-遥控器绑定) 提供直接绑定、换轴和构建示例。

所有车组的应用源文件都会参与编译，各车组内部模块可直接引用自己的参数头文件。独立主机测试也须显式传入两个宏，例如哨兵底盘使用 `-DCURRENT_BOARD=0 -DCURRENT_ROBOT=2`。

新增车型时，在根目录 `CMakeLists.txt` 中为 `BNGU_TARGET` 添加与 Keil 对应的宏映射，并在 `CMakePresets.json` 中增加配置和构建预设。
