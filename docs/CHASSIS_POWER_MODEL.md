# 哨兵底盘功率测算 v1

本模块为正式的反馈功率估算代码，不属于 TEMP_CHASSIS_VOFA 临时遥测。清理旧遥测时不要删除它。当前仅测算，不参与电机输出、PID、斜坡或原功率缩放。目标功率仍为 100 W；这版不能保证实际功率不超过 100 W。

## 公式与默认系数

P = idle + sum_drive(aD*max(0,I*w)+bD*I²+cD*w²) + sum_steer(aS*max(0,I*w)+bS*I²+cS*w²)。

参数在 app_sentry_power_model.h 的 APP_SENTRY_POWER_MODEL_DEFAULT_CONFIG；运行时在 app_sentry_chassis_debug.power.model_config 中，可经 Watch 修改，不写入闪存。

| 参数 | 初始值 | 来源与局限 |
|---|---|---|
| 驱动 a,b,c | 0.01914, 0.08948, 1.549e-5 | 用户提供的其他底盘参考值，未在本哨兵上拟合 |
| 转向 a | 0.741 | GM6020 手册转矩常数 0.741 N·m/A，仅作机械项的粗略起点，非整机输入功率拟合值 |
| 转向 b | 1.8 | 暂以手册相电阻 1.8 Ω 作有效损耗系数的占位起点；相电流/dq 定义会改变实际系数，不能当成已确认铜耗模型 |
| 转向 c | 0 | 未识别转速损耗，暂未计入，不表示没有该损耗 |
| idle_w | 4.708 W | 用户提供的四电调参考值，非本机空载实测值 |
| drive_feedback_a_per_lsb | 20/16384 | C620 反馈转换初始约定，需要对应实际电调验证 |
| steer_feedback_a_per_lsb | 3/16384 | 基于 GM6020 手册给定范围的反馈转换假设；手册没有单独明确反馈数值到 A 的比例，须实机确认 |

GM6020 手册印刷第 7 页（PDF 第 8 页）明确给出电流给定 ±16384 对应 ±3 A、反馈含实际转矩电流、速度单位 RPM；印刷第 11 页（PDF 第 12 页）给出转矩常数和相电阻。C620 中文部分第 32～33 页给出电流给定范围和转子 RPM 反馈。M3508 手册的 0.3 N·m/A 是减速电机参数，不能直接当作转子系 a=0.3 使用。

以上初始值仅用于跑通和比较，可能低估功率，未被当作保守上界。无实测数据，不能提供拟合度。两个型号分组，左右同型号先共享系数；不要将整车功率直接拟合成仅四台底盘电机的功率。

## 输入、索引与更新

使用 CAN 电机实际转矩电流反馈反馈[i].current，不使用 motor.current（PID/发送指令）。转子角速度 = 原始转子 RPM * 2π/60，不除以 19，也不使用底盘角速度。I 和 w 均保留同一电机原始反馈正方向，不再单独反转左轮。

motor_power_w/current_a/rotor_rad_s/raw_current/rotor_rpm 的索引：0 右驱动 0x201，1 左驱动 0x202，2 左转向 0x205，3 右转向 0x206。注意这与 wheel_cur[0]=左前、wheel_cur[1]=右后的数组顺序不同。

控制循环首先在关中断期间复制电机反馈；power_update() 再取得功率计快照，并更新本周期模型；正常和急停分支之前均执行。因此急停时也能查看电机反馈的剩余能耗。估算模块不向电机写任何指令。

## Watch

统一前缀：app_sentry_chassis_debug.power.model.

| 字段 | 含义 |
|---|---|
| drive_w / steer_w / idle_w / total_w | 驱动增量、转向增量、静态、总估算功率，W |
| motor_power_w[4] | 单电机估算增量，不重复分摊静态功率 |
| measured_raw_w | CAN 0x212 电压×电流的原始实测功率，W；无报文时为 0，须看 meter_seen |
| model_minus_measured_w | 算术差：模型−实测，W；comparison_ready=0 时不能作为拟合误差 |
| estimated_over_limit_w | max(0,total_w−tar_power)，仅作未标定预估提示 |
| raw_current[4] / rotor_rpm[4] | 原始采集值，保留以便重新换算与拟合 |
| current_a[4] / rotor_rad_s[4] | 按配置转换后的电流 A、转子角速度 rad/s |
| features[2][3] | 行0驱动、行1转向；列0=Σmax(0,I*w)，列1=ΣI²，列2=Σw²，便于分组回归 |
| calculation_ok | 配置数值通过计算检查；不代表物理准确 |
| inputs_seen | 启动后四台电机均至少收到过一帧；不代表持续新鲜/无掉线 |
| meter_seen | 启动后收到过通过现有功率计检查的报文；同样不保证新鲜 |
| comparison_ready | 输入齐全、功率计收到报文、且人工确认测量范围匹配后才为1；未做时间延迟补偿 |
| calibrated | 电流比例、模型系数、测量范围三个配置确认位均为1；默认0，不自动宣称已标定 |

建议先展开整个 model 结构体，再看 total_w、drive_w、steer_w、measured_raw_w。现有 power.measured_power 是低通后的功率；模型对照保存原始功率，避免把现有低通延迟误当成模型误差。电机与功率计并非同时采样，正式拟合仍需时间戳与延迟对齐；本版没有在线累计 R²。

## 原工程已有功率内容

- Drv/Drv_power_measure：CAN 0x212 协议，bat_v/100 * bat_i/100 得到 W。bat_i 无符号，不表示负回馈功率。
- App/sentry/app_sentry_common.h：SENTRY_CHASSIS_TAR_POWER=100 W。
- app_sentry_chassis.c：功率计回调、原子快照、35 Hz 低通、电压电流、功率 PID 和电流统一缩放；功率 PID 所有增益及输出界限均为0，所以当前正常分支的 scale=1，实际没有限功率。急停等 tar_power<=0 情况除外。
- App/common/communication/app_chassis_comm：0x112 发送实测功率×100，小端 int16；没有改成估算值。
- Drv/Drv_referee：机器人状态中有 chassis_power_limit、供电状态，power_heat_data 中有 buffer_energy；当前哨兵底盘没有使用它们做功率预算。此版本 0x0202 中旧功率字段已标为 reserved，不能沿用旧协议解释。

## 后续标定和控制

先确认 0x212 的测量支路是否包含两台3508及两台6020，且是否混入云台、小电脑等负载；有超级电容时还要明确传感器位置，避免混淆电机端功率与裁判侧功率。随后确认电流比例，采集静止、驱动、转向、不同速度负载与制动数据，分开训练/验证，约束系数非负，评估 W 误差和低估峰值。本模型截断负 I*w，不完整描述回馈/制动。

确认模型后才能基于候选输出预测功率并分配驱动/转向预算，同时处理积分限幅和饱和；不是把估算值换进原全零功率 PID 就完成100W控制。
