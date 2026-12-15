# 青岚仿真速度与运动约束

从工程根目录运行以下命令。**四款车的前进速度指令上限为 30 m/s，四旋翼的水平速度设定值上限为 20 m/s，固定翼的校准空速设定值上限为 60 m/s。** 人形机器人和机器狗沿用关节位置、速度及执行器限制。参数只作用于相应仿真入口，配置修改后重启仿真。

| 机型 | 默认上限 | 转弯参考 | 配置 |
|---|---|---|---|
| 四轮巡检车 car | 前进 30 m/s，倒车 3 m/s | 满速半径 ≥ 300 m | [car.toml](../config/car.toml) |
| 差速车 rover | 前进 30 m/s，倒车 1.5 m/s | 满速半径 ≥ 300 m，可在停车后原地转向 | [rover.toml](../config/rover.toml) |
| 轿车 sedan | 前进 30 m/s，倒车 15 m/s | 满速半径 ≥ 300 m | [sedan.toml](../config/sedan.toml) |
| 越野车 offroad | 前进 30 m/s，倒车 10 m/s | 满速半径 ≥ 300 m | [offroad.toml](../config/offroad.toml) |
| 四旋翼 quad | 水平速度设定值 20 m/s | 横向加速度 5 m/s² 时为 80 m | [flight.toml](../config/flight.toml) |
| 固定翼 plane | 校准空速设定值 60 m/s | 近地、无风、真空速约 60 m/s、横滚 40° 时约 437.5 m | [flight.toml](../config/flight.toml) |
| 人形机器人 humanoid | 26 个关节分别限制 | 按关节目标验收 | [关节说明](EMBODIED.md) |
| 机器狗 quadruped | 12 个关节分别限制 | 按关节目标验收 | [关节说明](EMBODIED.md) |

## 离线确认

从工程根目录运行。以下命令不连接飞控，不发布速度指令。

```bash
python3 tools/check_motion.py
python3 tools/check_airframe.py
python3 run.py plane --world config/motion_test.sdf --generate-only sim-output/plane
```

1. [运动学检查](../tools/check_motion.py) 调用车辆控制器，按 50 Hz 理想反馈检查超限请求、满速转弯、正常制动和轮速，另列出飞机的无风定高转弯估算。
2. [飞行器静态检查](../tools/check_airframe.py) 从 Harmonic 运行时生成的 SDF 读取质量、等效升阻面、推进参数，从默认场景读取重力。以上两条命令均支持 `--json`。请查看数值与风险提示，脚本执行成功只说明完成了计算。
3. 第三条命令导出场景和 `flight_limits.json`。该文件记录本次计划参数及理想转弯估算。确认参数实际生效需要查看运行时 SITL 日志。

## 四款车的速度和转向如何联动

跟踪器向 `/{机型}/cmd_vel` 发布 Twist。`linear.x` 是纵向速度 v，前进为正，倒车为负。`angular.z` 是横摆角速度 ω，逆时针为正。差速车以驱动轴中心为参考点，三款阿克曼车以后轴中心为参考点。控制器按车型读取 `[vehicle]`，处理换向、加减速和转向约束，再分配关节目标。验收时从 `/{机型}/odom` 读取速度反馈，并用 `/{机型}/map_pose` 对照实际轨迹。

| 车型 | 轮半径 m | 30 m/s 直行轮速 rad/s | 轮速上限 rad/s | 横摆角速度上限 rad/s | 低速几何最小半径 |
|---|---:|---:|---:|---:|---|
| car | 0.145 | 206.90 | 220 | 1.5 | 1.38 m |
| rover | 0.110 | 272.73 | 280 | 2.2 | 停车后可原地转向 |
| sedan | 0.335 | 89.55 | 100 | 1.0 | 5.16 m |
| offroad | 0.415 | 72.29 | 80 | 1.0 | 4.96 m |

- **先算弯道速度。** 行驶时按 `a_lat = |vω| = v²/R` 估算侧向加速度，默认上限为 3 m/s²。30 m/s 时满足该约束的最大横摆角速度约为 0.10 rad/s。半径 30 m 时侧向限速约为 9.49 m/s。若规划器在高速下请求急转，控制器会限制曲率，车辆可能偏离原路径。应在入弯前预留减速距离。
- **再核对轮速。** TOML 中前进与倒车上限都不能超过轮半径乘以轮速上限，否则启动时提示直行不可达。 设轮距为 B、轮半径为 r，左右驱动轮角速度分别为 `(v − Bω/2)/r` 和 `(v + Bω/2)/r`。阿克曼车还约束前轮机械角、转向速率和外前轮滚动速度。详情见[阿克曼控制器](../fleet/controller.py)和[差速控制器](../qinglan_rover/controller.py)。
- **区分正常停车与失效处理。** 正常加减速按仿真时间限制，换向先经过零速。默认速度指令超时 0.50 秒，阿克曼车另有 0.40 秒里程计超时。看门狗使用单调墙钟。超时清零控制目标，物理车体仍需时间停稳。
- **核对自定义配置。** 旧配置如显式写了原限速，应核对 `max_linear`、`max_reverse`、`max_angular`、`max_acceleration`、`max_deceleration`、`max_lateral_acceleration`、`max_wheel_speed`。倒车上限填正数。差速车的 [multi.toml](../config/multi.toml)、[32 线配置](../config/rover32.toml) 和[双 16 线配置](../config/dual16.toml) 使用相同运动约束。
- **核对毫米波关联。** 四车原配毫米波的 `velocity_limit` 显式设为 65 m/s。若两车各以 30 m/s 迎面驶来，径向相对速度可达 60 m/s。该字段只限定相邻帧候选距离差，不能增加探测距离，也不保证多目标时匹配唯一。无法唯一关联时速度可能为 NaN。

| 平台 | 加速 / 减速 (m/s²) | 0 到 30 m/s | 加速距离 | 30 到 0 m/s 正常制动距离 |
|---|---|---|---|---|
| car | 1.35 / 2.20 | 22.22 s | 333.3 m | 204.5 m |
| rover | 1.50 / 2.50 | 20.00 s | 300.0 m | 180.0 m |
| sedan | 2.00 / 4.00 | 15.00 s | 225.0 m | 112.5 m |
| offroad | 1.80 / 4.00 | 16.67 s | 250.0 m | 112.5 m |

表中时间和距离按匀加减速公式 `t = v/a`、`s = v²/(2a)` 计算。额外延迟 τ 还会增加约 `vτ` 的反应距离。30 m/s 相当于 108 km/h，现有近距感知量程不足以覆盖满速制动。普通地图和避障试验请根据可见距离另选车速。[短程直线示例](../tools/planner_demo.py) 的速度范围仍为 0.1～0.5 m/s。

使用[键盘工具](../tools/keyboard.py)时，`--speed` 默认为 0.8 m/s。`--radius` 是请求半径，车速较高时会受横摆和侧向加速度限制。启动器和键盘工具应加载同一份自定义配置。例如在两个 ROS 2 终端分别运行下列两行，ROS 1 用户在两条命令末尾都加 `--ros1`。

```bash
python3 run.py rover --world starter --config config/multi.toml
python3 tools/keyboard.py rover --config config/multi.toml --speed 0.3 --radius 1
```

## 飞行器与 PX4 SITL

[启动配置代码](../fleet/flight_limits.py) 读取 [flight.toml](../config/flight.toml)，在独立仿真目录中生成启动脚本副本 `rc.ql`。机型默认值加载后、控制模块启动前设置本次参数，随后用 `param compare` 复核。启动日志应出现 `Qinglan SITL checked`。若启动脚本没有唯一的 `rc.vehicle_setup` 入口、巡航等既有设置与上限冲突或回读不一致，检查本机 PX4 版本及机型配置。启动器不改原 PX4 源码、ROMFS 或实机参数。

| 环境 | 仿真入口与状态来源 |
|---|---|
| ROS 2 Humble / Jazzy | [安装助手](PX4_SETUP.md) 准备兼容的 SITL。Harmonic 飞行场景用 `--ros` 开启载荷和位姿桥接，另加 `--dds` 启动本次 Agent。已有 Agent 时省略 `--dds` |
| ROS 1 Noetic | [Classic 11](ROS1.md) 使用单独构建的 PX4 Classic 模型，飞控话题可用 [MAVROS](PX4_MAVROS.md)。已有 MAVROS 时省略 `--mavros` |
| Isaac Sim 5.1 | 飞机通过[飞行镜像](DUAL_SIM.md)接收 Gazebo 与 PX4 计算的位姿。由 Isaac 发布载荷时，Gazebo 飞机端省略 `--ros`，避免重复发布 |

只有实际运行 SITL 的飞行场景才会加载上述参数，动态 `dock` 按四旋翼处理。`--gazebo-only`、Classic 的 `--no-px4`、静态验码和展示模式均不运行飞控。仿真和实机共用算法时按[飞控接口指南](PX4_IO.md)分开配置数据源，`sim` 和 `real` 不负责写入飞行参数。

| 机型 | PX4 参数 | 数值与含义 |
|---|---|---|
| 四旋翼 | `MPC_XY_VEL_MAX` | 20 m/s，速度控制模式的水平速度设定上限 |
| 四旋翼 | `MPC_ACC_HOR_MAX` / `MPC_TILTMAX_AIR` | 5 m/s² 和 45°，实际加速度还受模式和可用推力约束 |
| 四旋翼 | `MPC_XY_VEL_ALL` / `SYS_VEHICLE_RESP` | −10 和 −0.4，使用独立参数，保留原有手动、任务巡航和垂直速度设置 |
| 固定翼 | `FW_AIRSPD_MAX` | 60 m/s，校准空速 CAS，保留机型原来的失速、最小及巡航空速 |
| 固定翼 | `FW_R_LIM` | 40°，适用于相应的定高类模式 |

飞行器的上限不自动改变任务速度，且不保证物理上一定能达到或绝不超速。四旋翼以 R = v²/a 估算，不能同时把全部水平加速度用于转弯和提速。定高协调固定翼转弯以 R = V²/(g tan φ) 估算，其中 V 为真空速。高空及有风条件需按真空速和风场重新计算，地面轨迹会变化。40° 横滚时载荷因子约 1.31，失速速度相对平飞提高约 14%。

Harmonic 四旋翼保留原动力模型。按 20 m/s 和 5 m/s² 横向加速度估算，仅计旋翼平移阻力时，推力需求上界约 29.17 N，倾角上界约 43.51°。模型理想静推合计 34.19 N。该估算未计机身阻力和执行器分配损失。

Harmonic 固定翼保持插件原转速上限，理想静推由 12 N 改为 18 N。在近地、无风、舵面中立且忽略俯仰力矩配平的一阶估算中，60 m/s 平飞所需阻力补偿约 13.36 N，40° 横滚时约 14.51 N。静态估算不覆盖螺旋桨前进比、飞控饱和、气动配平或风。Classic 的动力模型来自本地 PX4，需另验。

## 独立场地与实测验收

随包提供 [Gazebo Harmonic 空场](../config/motion_test.sdf)，平面 2400 × 1800 m、纵向标记间距 100 m。场地使用独立局部原点，传入完整相对路径，用 `--spawn` 指定局部位置。下面的命令从已加载 [ROS 2 环境](ROS2.md)的终端运行，每次选择一个机型。飞行示例需已加载 PX4 环境，外部 Agent 已启动时去掉 `--dds`。仿真域 42 为示例，不连接实机。启动器不会自动驾驶、解锁或起飞。

```bash
export ROS_DOMAIN_ID=42
python3 run.py car --world config/motion_test.sdf --spawn -800 0 0.015 0
python3 run.py rover --world config/motion_test.sdf --spawn -800 0 0.015 0
python3 run.py sedan --world config/motion_test.sdf --spawn -800 0 0.015 0
python3 run.py offroad --world config/motion_test.sdf --spawn -800 0 0.015 0
python3 run.py quad --world config/motion_test.sdf --ros --dds
python3 run.py plane --world config/motion_test.sdf --ros --dds
```

1. 先确认车型、场景和独立仿真域。以低速检查方向、制动和反馈，再分段验收速度。记录请求值、实际速度、角速度与时间戳。不要在小场地执行满速试验。
2. 车辆查看 `/car/odom`、`/rover/odom`、`/sedan/odom` 或 `/offroad/odom`，对照真值轨迹检查打滑、稳态速度与侧向加速度。若原生仿真出现打滑或转向滞后，请降低场景速度并核对接触参数。
3. 四旋翼使用有效的 [VehicleLocalPosition](https://docs.px4.io/v1.16/en/msg_docs/VehicleLocalPosition) 水平分量计算 `hypot(vx, vy)`。固定翼从仿真飞控日志核对 [AirspeedValidated](https://docs.px4.io/v1.16/en/msg_docs/AirspeedValidated) 的 `calibrated_airspeed_m_s` 及数据源有效性，同时检查高度、推力余量和持续速度误差。[地速示例](../tools/px4_state.py) 不能用于验收固定翼校准空速。离线计算仍需配合 PX4 和 Gazebo 动态试验。

## 后续增加模型

1. **先确定模型类型。** 复用现有阿克曼结构的新车，在 [fleet/road.py](../fleet/road.py) 的 `SPECS` 登记独立车型名和机械参数，核对 [fleet/profiles.py](../fleet/profiles.py) 的车型分组，新增对应的 `config/<车型名>.toml`。几何和关节限值来自模型，速度、加减速和传感器配置由 TOML 提供。使用新的转向或驱动形式时，还要增加匹配的控制器和执行器分配。
2. **接通模型和约束。** 将轮式车型接入 [fleet/motion.py](../fleet/motion.py) 的统一运动参数入口。新飞机需在 [fleet/flight_limits.py](../fleet/flight_limits.py) 的 `FIELDS` 登记字段、范围、PX4 参数映射和适用的机动公式，同时更新飞行 TOML。所有新机型都要核对 [fleet/assemble.py](../fleet/assemble.py) 的机型、出生点和场景装配。飞机还要核对 SITL 机型编号、执行器和仿真传感器。
3. **逐端接入。** 检查启动器、坐标与话题清单、相关 ROS 1 / ROS 2 桥接和 Isaac Sim 适配。更新键盘控制、预览、手册及显式列举车型的检查工具。只增加一个配置文件无法完成新机型接入。
4. **补齐回归测试。** 轮式车型至少覆盖正反向、换向、急转、轮速、超时和停车。飞机检查参数导出、独立启动目录和功率或推力约束。按需扩展检查工具，再用 Python 3.11 或更高版本执行 `python3 workspace.py build` 和 `python3 workspace.py check`。ROS 1 原生插件变化后按 [Noetic 手册](ROS1.md)重新编译，最后在目标后端实测。

参数依据见 [PX4 v1.16 参数表](https://docs.px4.io/v1.16/en/advanced_config/parameter_reference)、[PX4 参数命令](https://docs.px4.io/v1.16/en/modules/modules_command) 和 [固定翼调试指南](https://docs.px4.io/v1.16/en/config_fw/position_tuning_guide_fixedwing)。
