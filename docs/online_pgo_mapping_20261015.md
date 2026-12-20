# 探索模式三维回环与历史地图重建

探索模式默认采用 FAST-LIO 前端＋三维 GICP 回环验证＋GTSAM iSAM2 位姿图优化。`online_pgo_node` 是 `/map` 和 `map → odom` 的唯一发布者，不再同时启动 slam_toolbox。已有地图模式的 GICP 定位、MPPI、巡检、受击自旋和 CAN 仲裁继续使用各自链路。

## 启动

只采集地图、手动移动车辆时，使用 [README 5.9 仅建图入口](../README.md#mapping-only-real)，包含实机完整命令、遥控采集和保存方法；本节下方的 explore 入口会自动导航探索。

关闭旧导航，在项目根目录加载环境后运行：

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sim_bringup sim_nav_3d_total.launch.py \
  navigation_mode:=explore gui:=true use_rviz:=true use_ui:=true
```

实机同一后端：

```bash
ros2 launch real_bringup real_nav_3d_total.launch.py \
  navigation_mode:=explore use_ui:=true
```

在线地图从有效点云开始生成，底盘与导航就绪后自动探索。界面暂停移动不会停止地图更新。无需先验 PCD 或巡检文件；Gazebo 真值不输入建图。

## 回环和修图过程

1. 同步 `/fastlio2/body_cloud` 与 `/fastlio2/lio_odom`，只接受相同车体系、时间差不超过 20 ms 的有限数据。
2. 按实际位姿增量保存关键帧，保留原始车体坐标点云；局部里程计连续由 FAST-LIO 提供。
3. 在历史关键帧附近寻找回环，排除相邻时间/序号、没有实际行驶距离的候选；历史目标子图不混入当前扫描。
4. 三维 GICP 验证残差、重合率和修正幅度，连续两个关键帧给出相近的修正才接受；回环因子使用 Huber 鲁棒核。
5. 优化历史位姿，暂时撤销地图就绪许可。导航客户端取消旧 action，最终速度适配器停止平移及受击自旋，原有近障碍/超时保护继续生效。
6. 独立线程使用优化后的所有关键帧，从空栅格重建障碍、观测自由空间和未知区域。旧墙体栅格不会仅因历史版本而残留。随后提交对应的地图/全局 TF 修正，恢复许可；等待至少 1 秒让代价地图更新后重新规划。未确认的回环不会修图。

图优化保持首帧为地图锚点；在线版本约束 roll/pitch/z，提供平面导航地图。保存的关键帧和位姿可用于离线生成同坐标 PCD／二维图。

栅格投影使用高度范围内的真实返回射线，障碍证据优先，未观测区域保留未知。静止时持续重发已有地图，避免暂停后因地图接收过期而无法恢复探索。当前按静态场景累计，不提供动态物体的时间衰减。

## 参数和观测

配置：[exploration_pgo.yaml](../src/rm_bringup/real_bringup/config/exploration_pgo.yaml)。实机和仿真一键入口均支持：

```bash
ros2 launch sim_bringup sim_nav_3d_total.launch.py \
  navigation_mode:=explore pgo_params_file:="$PWD/src/rm_bringup/real_bringup/config/exploration_pgo.yaml" \
  gui:=true use_rviz:=true use_ui:=true
```

| 参数 | 默认 | 作用 |
|---|---:|---|
| key_pose_delta_trans | 0.20 m | 关键帧平移增量 |
| key_pose_delta_deg | 10° | 关键帧旋转增量 |
| loop_search_radius | 2.5 m | 位姿附近候选搜索范围 |
| loop_time_threshold | 15 s | 与历史帧的最小时间间隔 |
| loop_min_path_length | 4 m | 中间实际里程计路径长度下限 |
| loop_min_index_separation | 15 | 与历史帧的关键帧序号间隔 |
| loop_confirmations | 2 | 连续相容候选确认次数 |
| loop_interval | 10 s | 接受回环后的最小间隔 |
| loop_score_threshold | 0.02 m² | GICP 对应点均方距离上限 |
| loop_correspondence_distance | 0.5 m | 有效对应距离上限 |
| loop_min_inlier_ratio | 0.65 | 有效对应点比例下限 |
| loop_max_translation / rotation | 1 m / 15° | 回环刚体修正幅度上限 |
| map_update_interval | 1 s | 有新关键帧或停车辅助观测时的地图更新请求周期 |
| maximum_keyframes | 3000 | 资源上限，到达后撤销运动许可并报告 |

默认地图分辨率为 0.05 m，障碍高度 0.10～1.50 m，地面返回下界 -0.15 m。需与场地地面高度、实际障碍和传感器覆盖核对。

`slam_params_file` 是旧二维建图入口的兼容参数，新的探索后端不读取它；调整回环应使用 `pgo_params_file`。先验定位的 `localizer_backend` 不控制这里的回环算法。

```bash
ros2 topic echo /pgo/status
ros2 topic echo /pgo/map_ready --qos-durability transient_local
ros2 topic info /map --verbose
ros2 run tf2_ros tf2_echo map odom
```

`/pgo/status` 包含 revision、keyframes、loops、loop_status 和 inlier_ratio。`confirming` 表示尚待连续确认；`accepted` 表示新回环被加入图；loops 是累计接受次数。`/pgo/map_ready` 为修图期间的运动许可门控。RViz 可显示 `/pgo/optimized_path`（Path）。

回环不等于任意时刻全局重定位。未回访可辨认区域、漂移超过候选范围、重复走廊、遮挡和不正确的前端位姿仍可能导致漏检或误检，当前没有 Scan Context 等全局地点检索。仿真时钟重置后需重启整套探索；关键帧上限或地图构建错误会锁定运动许可，需检查后重启。地图会修正已经观测的历史区域，但不能凭回环补出未扫描的房间。

## 保存

在线 PGO 的保存服务现在一次导出同一快照的静态 PCD 和二维地图，默认进行多帧三维一致性过滤；原始关键帧另行保留。先停车，等回环修图和过滤完成后保存：

```bash
export EXPLORE_DIR="$PWD/maps_output/explore_20261015"
mkdir -p "$EXPLORE_DIR/pgo"
ros2 service call /pgo/save_maps interface/srv/SaveMaps \
  "{file_path: '$EXPLORE_DIR/pgo', save_patches: true}"
```

部署时使用同目录的 `map.yaml` 和 `map.pcd`。`patches/poses.txt/frame_times.txt` 是未删点的观测及优化轨迹；`dynamic_filter.yaml/filter_metadata.yaml` 记录参数、删点数量和资源状态。继续使用 `tools/build_prior_map.py` 或 HBA 优化位姿时，默认调用同一个 C++ 清理器重新判断动态点，最终两图使用同一结果。实时避障扫描不删行人。详见 [动态点清理](static_map_filter_20261015.md)。

## 编译和验证

工作区和系统同时装有 GTSAM，原缓存曾选择系统头文件却在运行时加载工作区库，导致符号错误。PGO 的包依赖已改为工作区包名 `gtsam`，并清理缓存重编译。迁移到已有旧缓存的机器时使用：

```bash
colcon build --packages-select pgo --cmake-clean-cache --cmake-args -DBUILD_TESTING=ON
colcon build --packages-select rm_bnrobot_function real_bringup sim_bringup rm_bnrobot_nav
source install/setup.bash
ctest --test-dir build/pgo -R '^online_mapping_test$' --output-on-failure
```

合成测试覆盖：已知漂移闭环、首帧固定、历史位姿变化、无关场景拒绝、重建后旧墙体消失，以及自由/未知语义。合成闭环将约 0.532 m 末端误差降至约 0.010 m；该数字仅用于验证后端优化，不能当作实机精度。

Gazebo 右下房间进出往返：

| 指标 | 本次结果 |
|---|---:|
| 路线目标完成 | 9/9 |
| 接受的三维回环 | 2 |
| 实际行驶距离 | 18.95 m |
| 最大位置误差（初始对齐后） | 0.074 m |
| 最终墙体位置误差 P95 | 0.166 m |
| 返回后房间已观测栅格 | 2088 |
| 车体中心到真实障碍最小距离 | 0.603 m |

地图在回环后重建，导航继续完成路线，圆形 0.43 m 净空验收通过。此次自然仿真没有复现用户原先的大幅错位，因此不能据此宣称所有偏移已消除或达到厘米级建图；已知漂移纠正另外通过合成测试验证。

[房间往返结果](../log/exploration_collision_20261014/online_pgo_room/result.json) · [房间运行日志](../log/exploration_collision_20261014/online_pgo_room/nodes.log)。ROS 测试覆盖地图重建许可、旧 action 取消、新目标恢复、TF 修正、静止地图持续发布及地图保存；专项测试区分了点云暂时领先 `/clock` 与真正的时钟回退。受击自旋、近墙和断流保护也已回归。测试证据归档于 `log/online_pgo_20261015/`。

最终自动前沿探索回归（含启动时钟修复）：完成 11 个前沿目标，实际行驶 12.43 m，触发 3 次回环；最大位置误差 0.105 m、最终墙体误差 P95 0.123 m、最小中心障碍距离 0.724 m。测试中断避障扫描后最终指令归零，通过断流停车断言。测试停止时仍在探索，不表示完整覆盖全场。

[自动探索结果](../log/exploration_collision_20261014/online_pgo_auto_final/result.json) · [时钟专项](../log/online_pgo_20261015/clock_test.log) · [静止发布和保存](../log/online_pgo_20261015/replay_verified.log) · [修图门控](../log/online_pgo_20261015/mapping_gate_verified.log) · [受击自旋回归](../log/online_pgo_20261015/spin_mapping.log)。早期 `online_pgo_auto` 记录保留了时钟门控误判，不能当作通过记录。
