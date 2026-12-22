# 按车组和板型编译固件

在仓库根目录运行 `cmake --list-presets`。每个 Keil Target 都有 Debug 和 Release 两种预设，配置和构建使用同名预设。

| Keil Target | Debug 预设 | Release 预设 | CURRENT_BOARD | CURRENT_ROBOT |
|---|---|---|---:|---:|
| SENTRY_Chassis | SENTRY_Chassis_Debug | SENTRY_Chassis_Release | 0 | 2 |
| SENTRY_Gimbal | SENTRY_Gimbal_Debug | SENTRY_Gimbal_Release | 1 | 2 |
| ARMORED_Chassis | ARMORED_Chassis_Debug | ARMORED_Chassis_Release | 0 | 0 |
| NAVIGATION_Chassis | NAVIGATION_Chassis_Debug | NAVIGATION_Chassis_Release | 0 | 3 |

例如，构建哨兵底盘调试固件时执行以下命令。

```sh
cmake --preset SENTRY_Chassis_Debug
cmake --build --preset SENTRY_Chassis_Debug
```

产物位于 `build/SENTRY_Chassis_Debug/BNGU_Control_System.elf`。其他预设各自使用 `build/<预设名>/`，烧录前核对目录和配置日志里的板型、车组。

- CLion 中重新加载 CMake 项目，在 CMake 设置里启用需要的预设，然后切换对应的 Profile。可执行目标仍为 `BNGU_Control_System`。
- VS Code 使用 CMake Tools 的 `CMake: Select Configure Preset`，再选择对应的 Build Preset。
- 原来的 `Debug` 和 `Release` 仍可使用。未传入宏时，通用预设按 `Self_core/project_cfg.h` 选择。不要在车型预设中额外用编译参数重复定义 `CURRENT_BOARD`、`CURRENT_ROBOT`。

新增车型时，在根目录 `CMakeLists.txt` 中为 `BNGU_TARGET` 添加与 Keil 对应的宏映射，并在 `CMakePresets.json` 中增加配置和构建预设。
