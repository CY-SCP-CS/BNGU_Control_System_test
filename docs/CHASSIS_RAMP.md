# 当前使用：只更新底盘板的斜坡/小陀螺旁路

本版只修改底盘控制实现，不要求修改或烧录云台。继续使用云台原有的 0x111 底盘速度报文及现有方向映射，不新增协议或角度信息。

## 烧录

打开 MDK-ARM/BNGU_Control_System.uvprojx，选择目标 BNGU_Control_System，编译并下载到底盘板。不要为这次修改烧录 BNGU_Control_System_Gimbal 目标。交付文件为 sen_chassis_only_spin_bypass.hex。

云台目前运行的固件保持原样；此前交付的云台实验固件不需要为此版本更新。本次没有修改云台源文件和 PID。

## 行为

- 直行或很小的旋转指令：底盘对车体系 vx/vy 的二维增量执行斜坡。
- 有明显旋转指令：平移直接通过，与之前关闭平移斜坡时的处理一致，保留正常的自转叠加平移方向。
- 旋转指令回零后，在旋转目标减速阶段仍继续旁路；减到退出阈值后从当前平移输出接回斜坡。
- 急停立即清零并复位规划历史，解除后重新起步。
- 旋转本身仍有角加速度限制；PID、机械参数、方向映射不变。

不使用轮速估计的角速度来旋转规划历史。模式只根据已收到的旋转指令和同变化率的旋转目标判断，并不测量实车是否真正停止旋转。

## 参数

在 Self_core/App/sentry/app_sentry_common.h 中：

```c
#define SENTRY_CHASSIS_RAMP_ENABLE 1
#define SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 3000.0f
#define SENTRY_CHASSIS_ANGULAR_ACCEL_RAD_S2 9.0f
#define SENTRY_CHASSIS_SPIN_BYPASS_ENABLE 1
#define SENTRY_CHASSIS_SPIN_ENTER_RAD_S 0.5f
#define SENTRY_CHASSIS_SPIN_EXIT_RAD_S  0.3f
```

平移 mm/s²，旋转 rad/s²。旁路进入/退出阈值为 rad/s；中间区域维持原模式，减少中位抖动引起的切换。旁路期间不限制平移起步、减速和换向，响应会更直接。

Watch：

```text
app_sentry_chassis_debug.motion.planar_ramp.spin_bypass  // 1=平移旁路
app_sentry_chassis_debug.motion.cmd_speed              // 收到的原始限幅指令
app_sentry_chassis_debug.motion.tar_speed              // 实际送入逆解的目标
```

高转速时，cmd_speed 和 tar_speed 的 vx/vy 应一致；普通直行时，tar_speed 逐步跟随 cmd_speed。旋转分量仍逐步跟随。

## 复测

只烧录底盘后，依次观察直行起停、原地自转、自转叠加前后左右平移、退出自转后的直行。主机测试覆盖旧格式速度报文进入控制、正反及变速自转、直行斜坡、旁路退出、模式滞回和急停。软件编译与测试不能代替实车结果。