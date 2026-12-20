# 受击自动自旋与 MPPI 同时导航（2026-10-14）

受击自旋保留为必要功能。实机三维入口已使用固定朝向的虚拟导航参考系，让车辆旋转期间仍能沿规划方向平移；底层通信与停止优先级继续保留。

## 运行

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch real_bringup real_nav_3d_total.launch.py
```

默认自旋速度 1 rad/s、持续 10 秒，可在启动时设置：

```bash
ros2 launch real_bringup real_nav_3d_total.launch.py \
  spin_speed:=1.0 spin_duration:=10.0
```

当前 0x120 协议的角速度限制保持原实现的 ±1 rad/s；`spin_speed` 必须非零且在此范围内。改变符号可改变自旋方向。自旋期间再次受击不延长当前这一轮；结束后新的受击可以再次触发。

分步启动：`real_nav_3d.launch.py` 已启动速度/里程计适配器，再运行以下 CAN 节点，避免重复启动：

```bash
ros2 run can_twist can_twist_node --ros-args \
  -p allow_rotation:=true -p spin_enabled:=true \
  -p require_spin_permission:=true -p linear_limit:=1.0
```

实机 `real_nav_3d_total.launch.py` 与仿真 `sim_nav_3d_total.launch.py` 现已共用虚拟坐标、MPPI、运动仲裁和 CAN 编码。仿真使用 dry-run 编码载荷解码后驱动 Gazebo，详见 [一致性检查](sim_real_parity_20261014.md)。旧 AMCL 入口和单独 `gazebo_sim.launch.py` 不属于这套完整测试链路。

## 触发和停止规则

- `/own_para` 的有效血量下降，且 `hp_deduction_reason=0`（ARMOR_ATTACKED）时触发。第一帧血量仅建立基线；碰撞等其他扣血原因不触发。
- 首个导航目标前或到点停留期间，在里程计正常时也可受击原地自旋。
- 导航零速度表示停止平移，**允许已经触发的自旋继续至本轮结束**。完整停止使用 `/emergency_stop=true`。
- 急停优先于自旋；数据无效、里程计超过 250 ms 未更新、正在移动时导航指令超过 250 ms 未更新，都禁止自旋。停止或断流取消当前自旋，不在数据恢复后重放旧受击事件。
- 解除急停后需重新提供导航指令；旧移动指令不缓存重放。

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: false}'
```

## 坐标与速度链路

```mermaid
flowchart LR
  L[FAST-LIO：真实 base_link 位姿] --> V[nav_base_link：跟随轴心、相对 odom 朝向固定]
  V --> O[/navigation/odom]
  O --> N[Nav2 MPPI：平移规划]
  N --> S[速度平滑器 /nav_cmd_vel]
  S --> A[按实时车体 yaw 转换 /cmd_vel]
  H[OwnPara 受击事件] --> C[CAN 仲裁：叠加自旋]
  A --> C
  C --> B[底盘：平移和自旋同时执行]
```

`base_link → nav_base_link` 只抵消实际平面 yaw，不修改 LIO 的 `odom → base_link`。`nav_base_link` 与 odom 的朝向相同、原点在车体轴心。Nav2 所有 robot_base_frame 指向这个参考系，局部代价地图仍在 odom，全局代价地图仍在 map。

MPPI 的 `wz_max=0` 表示**虚拟导航参考系不旋转**，不是禁止物理底盘旋转。速度平滑器输出 `/nav_cmd_vel`，适配器按 yaw 做 `R(-yaw)` 变换，再发送车体速度。例如 odom 中向前 0.2 m/s，车体转到 90° 时，对应车体速度约 `(0,-0.2)` m/s，世界行驶方向保持不变。

Nav2 使用 `/navigation/odom`：位置来自真实车体轴心，朝向固定；线速度由轴心位置差分计算，避免将偏心 IMU 的旋转线速度当作车体平移速度。其角速度为 0 是这个虚拟参考系的定义。原 `/fastlio2/lio_odom` 仍供三维 localizer 使用。

CAN 一键入口的 `linear_limit=1.0` 是物理车体系每轴协议上限。MPPI 虚拟系每轴仍限制 ±0.5 m/s；向量旋转后某个物理分量可能达到约 0.707 m/s，所以不能再逐轴截成 0.5，否则会改变规划速度的方向或大小。

恢复行为的速度也先经过同一个平滑/变换链路，避免 BackUp 绕过坐标变换。

## 旋转避障包络

机器人矩形尺寸 0.633×0.526 m，轴心到角点约 0.4115 m。实机三维局部/全局代价地图使用 `robot_radius=0.43`、`footprint_padding=0.02`，覆盖矩形在各个 yaw 下的旋转范围。

Humble MPPI CostCritic 同时切换 `consider_footprint=false`，使用圆形代价模式；不再配置相互冲突的矩形 footprint。这会降低窄通道通过能力，是支持连续自旋的几何代价。受击时进入狭窄区域的策略仍需现场验证。

## TF 发布修复

整链路测试发现 ICP 匹配耗时可阻塞 `map → odom` 发布。localizer 现在有独立 TF 定时器，使用最新同步传感器时间戳和最后一次接受的偏移发布；匹配结果与 TF 读取通过同一状态锁保护。没有通过虚构未来时间戳来掩盖延迟。

首次定位成功前仍不发布 map→odom；30 cm / 10° 跳变门限及显式重定位规则保留。这个改动提高 TF 可用性，不意味着历史定位成功状态已变为实时质量状态；审查报告中的 P1 定位质量管理仍需后续处理。

## 验证范围与结果

1. 隔离 ROS 域、dry-run CAN：受击判定、首目标前/到点后的原地自旋、三个车体朝向下的行驶方向、自旋到时结束、急停、断流和非受击扣血。
2. 真实 Nav2 MPPI + ICP + 配对 PCD + 运动学虚拟底盘：目标从 `(-1.96,-1.85)` 到 `(1.04,-1.85)`，导航成功；一轮记录自旋期间平移约 2.72 m，累计旋转约 6.04 rad，到点误差约 0.213 m，满足配置的 0.25 m 容差。
3. 独立 TF 定时器改动后，原 ICP 跳变拒绝与手动重定位回归通过。

日志：[spin_navigation_20261014](../log/spin_navigation_20261014)，可复现测试：

```bash
ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1 python tools/tests/spin_navigation_smoke.py
ROS_DOMAIN_ID=192 ROS_LOCALHOST_ONLY=1 python tools/tests/spin_nav2_kinematic_test.py
```

测试不打开 USB、不运行 Livox、不控制实车。运动学底盘和合成点云验证了坐标与软件控制链路，未覆盖实车轮滑、MCU轴方向、CAN延迟、IMU噪声和旋转时雷达扫描去畸变。实车仍需低速检查轴心轨迹和自旋时定位稳定性。
