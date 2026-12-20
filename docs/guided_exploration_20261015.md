# 未知目的地的逐段探索导航

可以一边走一边建图到未知目的地。在线地图中未知栅格尚未证明可以通行，所以不直接让 Nav2 在灰色区域规划路径：用户标的点作为最终探索意图，探索器逐段选择已观测、具有净空且当前可达的前沿，建图扩展后继续靠近目的地。

## 界面使用

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sim_bringup sim_nav_3d_total.launch.py \
  navigation_mode:=explore use_ui:=true gui:=true
```

关闭旧完整导航后重启，才能加载新的程序。

- 在自动探索界面双击灰色未知区域，自动切到 **探索到目标 · 逐段建图前往**；点击开始。
- 目标在已观测区域时，可使用 **手动导航**，直接交给 Nav2。
- 可以手动选择“探索到目标”，编辑／选中表格里一个目的地后开始；同一在线 SLAM 继续建图。
- 界面同时显示当前中间点和最终目的地；这两个点之间没有画成假想的可通行路线。
- 暂停、继续、取消和急停作用于同一客户端；切回自动探索后开始，清除最终目的地并恢复普通前沿探索。

不加载旧 PCD／地图。实际导航仍使用 SmacPlanner2D + MPPI，禁止在未知栅格中直接穿行。

## 实现与边界

`ConfigurePatrol.mode=explore_goal` 携带一个 map 坐标系目的地。C++ 客户端通过保留最新消息的 `/navigation/exploration_target` 发布探索意图，自己不把未知目的地直接发给 NavigateToPose。前沿节点选择方向更接近目的地的安全中间点，经原 `/navigation/exploration_goal` 和同一个客户端执行。

最终目标变成已观测自由空间、净空充足并与机器人连通后，才发送最终坐标。已成功的前沿不阻挡最终目标；失败的目标仍有暂时避让。到达后保持完成状态，不继续自动选其他前沿。

45° 倾斜雷达对后方低处的可见范围受限。目标探索中，按当前前沿方向控制物理车体扫描朝向，最大 0.4 rad/s；虚拟导航参考系继续承担 MPPI 平移。受击自旋优先于扫描转向，仍能边导航边受击自旋；扫描过期、近障碍扫掠保护和急停规则继续有效。

如果地图显示最终点在障碍中，会显示目的地被阻挡。没有可达前沿时等待新观测，不让车盲目穿过未知障碍；没有实现穿过封闭房间或小于车体净空的通道。

新增功能不代表定位误差已消除。Nav2 原到点容差为 0.25 m；本次实际终点误差记录为约 0.366 m，包含定位误差与控制到点容差。

## 同时修复的启动等待

实测用户旧进程停在 inactive：规划器已经完成 configure，但 DDS 没有成功发送 `/planner_server/change_state` 回复，标准生命周期管理器一直等待。默认 Fast DDS 异步发布不足以完全避免它，隔离测试仍出现过同类错误。

项目现在使用本地 `lifecycle_manager_resilient`，从 [Nav2 1.1.20 官方实现](https://raw.githubusercontent.com/ros-navigation/navigation2/1.1.20/nav2_lifecycle_manager/src/lifecycle_manager.cpp) 保留标准节点管理和 bond 机制，加入切换回复的 2 秒超时、实际状态复查和有限重试。已经到达期望状态时继续下一阶段，避免重复配置。未改变系统 ROS 安装。

故障注入测试把已经完成的 configure 回复延迟 3 秒，仍自动进入 active，且 configure 只执行一次。最终 Gazebo 测试真实发生了 controller_server 回复丢失，恢复版本复查状态后完成启动。

## 验证

- 实际 Qt + C++ 客户端 + 模拟动作服务：未知地图标点进入目标探索；不向 Nav2 直接发送未知目的地；已知中间点可以执行；普通巡检、正式模式、暂停、急停和手动接管回归通过。
- 受击自旋／CAN 干运行测试：探索转向正常到达下发链路，受击自旋优先，近墙保护仍允许安全后退，断流停车通过。
- 前沿单元测试：不同未知目的地方向改变前沿选择，所有中间点仍在已观测可达空间。
- Gazebo：未知目的地设为世界坐标 `(3,-5)`，位于右下房间。仅测试进程使用场景真值验收，导航没有接入真值。

| 指标 | 最终实测 |
|---|---:|
| 中间／最终目标完成 | 8 / 8 |
| 实际行驶距离 | 17.37 m |
| 最终房间已观测栅格 | 9956 |
| 最大定位误差 | 0.210 m |
| 实际终点离目的地 | 0.366 m |
| 最小车体中心到障碍距离 | 0.609 m |
| 最终墙体误差 P95 | 0.164 m |

本轮无碰撞，探索器最终状态为 `destination_reached`。这验证了一条未知房间的路线，不等于所有场景和实机均已验证。

[完整结果](../log/exploration_collision_20261014/guided_final/result.json) · [轨迹与误差图](../log/exploration_collision_20261014/guided_final/trajectory.png) · [界面测试](../log/map_click_20261014/ui_guided_final.log) · [生命周期故障恢复](../log/map_click_20261014/lifecycle_recovery.log)
