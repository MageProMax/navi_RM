# 建图流程（仿真 / 实机）

适用本仓库、ROS 2 Humble。流程：**加载环境 → 启动建图 → 手动走场 → 回访闭环 → 停车保存 → 检查地图**。
两种环境均使用 FAST-LIO + 三维回环 PGO，仅建图，不启动自动导航；最终同时保存配对的二维地图和 PCD。

**当前实机场地采集：雷达位于车体左侧 0.22157 m，无前向偏移；实机／仿真 TF 与 FAST-LIO 外参已按此位置同步。执行第 1、3、4 节，底盘全程使用原有遥控器。**

## 1. 公共准备

**每个新终端先执行：**

```bash
cd /home/mage/navigation/nav_rm_dualRadar
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
```

首次使用需先按 [README 环境与依赖](../README.md#3-环境与安装依赖) 安装依赖并编译；首次编译时，在加载工作区前执行：

```bash
colcon build --parallel-workers 2
source install/setup.bash
```

启动前停止旧导航、建图、Gazebo 和独立雷达驱动，避免重复发布点云或 TF。独立雷达驱动需要保留时，实机入口设置 `start_lidar:=false`。以下仿真、实机流程二选一。

## 2. 仿真建图

**终端 A：启动 Gazebo、FAST-LIO、PGO 和 RViz。**

```bash
ros2 launch real_bringup mapping_3d.launch.py \
  backend:=sim gui:=true use_rviz:=true \
  world:="$PWD/src/rm_bnrobot_sim/world/custom_room.world" \
  lio_config:="$PWD/src/rm_bnrobot_nav/config/lio_sim.yaml" \
  pgo_params_file:="$PWD/src/rm_bringup/real_bringup/config/exploration_pgo.yaml" \
  initial_pose_x:=-1.96 initial_pose_y:=-1.85 initial_pose_yaw:=0.0 \
  cmd_vel_topic:=/mapping/cmd_vel
```

确认 Gazebo 正在运行、没有暂停，让车静止至少 5 秒，等待 `IMU initialized` 和 RViz 地图更新。仿真时间由入口自动开启。

**终端 B：键盘控制走场。** 首次缺少键盘控制包时安装：

```bash
sudo apt install ros-humble-teleop-twist-keyboard
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/mapping/cmd_vel \
  -p use_sim_time:=true -p speed:=0.15 -p turn:=0.3
```

保持终端 B 获得键盘焦点：`i` 前进、`,` 后退、`j/l` 左右转、`k` 停车。缓慢走遍通道、房间与转角，再回访已走过的区域。采集完成按 `k`，退出键盘控制后明确发送零速度：

```bash
ros2 topic pub --once /mapping/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

保持终端 A 运行，转到第 4 节保存。

## 3. 实机场地建图（原有遥控器驾驶）

### 3.1 沿用当前 TF 与外参，检查雷达网络

本次使用已修正为左侧安装的 `bnbot_real.xacro` 和实机 `lio.yaml`。建图时 TF 分工如下：

```text
map ── online_pgo ──> odom ── FAST-LIO ──> base_link
                                            ├── URDF ──> mid360 ──> livox_frame
                                            └── URDF ──> livox_imu
```

`base_link` 位于车体中心竖直轴的地面投影，x 向前、y 向左、z 向上。雷达安装位置为 `[0, 0.22157, 0.33018] m`（车体左侧，无前向偏移）。雷达自身 x 轴朝车头正前方，z 轴朝左上方；按右手系，y 轴朝左下方。沿用约 45° 倾角，安装旋转为 `roll=-0.7854 rad, pitch=0, yaw=0`，高度保持原配置。FAST-LIO 的 `r_bi/t_bi` 已对应此安装，IMU 原点为 `[0.011000000, 0.206840878, 0.282513959] m`。驱动 JSON 的 `extrinsic_parameter` 保持零值，安装变换交给 URDF 与 FAST-LIO 配置处理。

更新安装配置与建图射线起点后，先编译安装并重新加载环境，再重启建图入口：

```bash
colcon build --packages-select rm_bnrobot_sim rm_bnrobot_nav fastlio2 pgo real_bringup --parallel-workers 2
source install/setup.bash
```

入口会启动自己的 `robot_state_publisher`；先停止原先单独启动的安装 TF 发布节点，以及旧导航、localizer、其他 FAST-LIO/PGO、AMCL 或 slam_toolbox，保证每段 TF 只有一个发布者。底盘保留原有遥控模式。

**检查 Mid-360 网络。** 当前配置：主机 `192.168.1.5`，雷达 `192.168.1.154`；网口静态 IP、雷达实际 IP 与配置应一致。

```bash
ip -br addr
ping -c 3 192.168.1.154
```

网络地址一致时直接继续。地址确实不同时，才修改 `src/livox_ros_driver2/config/MID360_config.json` 中的主机地址及 `lidar_configs` 地址；修改后重新安装配置：

```bash
colcon build --packages-select livox_ros_driver2
source install/setup.bash
```

### 3.2 启动建图

**终端 A：一条命令启动雷达、安装 TF、FAST-LIO、PGO 和 RViz。**

```bash
ros2 launch real_bringup mapping_3d.launch.py \
  backend:=real start_lidar:=true use_rviz:=true \
  model:="$PWD/src/rm_bnrobot_sim/urdf/bngu_sentinel/bnbot_real.xacro" \
  lio_config:="$PWD/src/rm_lio/FASTLIO2_ROS2/fastlio2/config/lio.yaml" \
  pgo_params_file:="$PWD/src/rm_bringup/real_bringup/config/exploration_pgo.yaml" \
  rviz_config_file:="$PWD/src/rm_bringup/real_bringup/rviz/mapping_3d.rviz"
```

若雷达驱动已经单独运行，将 `start_lidar` 改为 `false`。实机时间自动设为 `use_sim_time=false`。此入口只负责采集和建图，不启动 Nav2、自动探索或 CAN 导航下发；无需键盘遥控节点，也无需向 `/mapping/cmd_vel` 发指令。`initial_pose_x/y/yaw` 仅供仿真生成车辆使用，实机不需要填写；地图坐标由本次初始化建立。

### 3.3 静止初始化、检查、遥控走场

**终端 B：检查数据，每项持续输出后按 Ctrl+C 再执行下一项。**

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /fastlio2/lio_odom --once --field pose.pose
ros2 run tf2_ros tf2_echo map base_link
```

启动后保持车辆静止至少 5 秒，直到终端 A 出现 `IMU initialized`；初始化期间不要推车或转动底盘。`/livox/lidar` 应持续输出（当前驱动设为 10 Hz），IMU 应持续输出，里程计与 `map → base_link` 应可读取。若一直没有里程计，先解决雷达／IMU 数据或静止初始化问题，再开始采集。

RViz 的 Fixed Frame 使用 `map`，确认 `/fastlio2/body_cloud` 和 `/map` 更新，静止时墙体不持续漂移，地面没有大面积变成障碍。

1. 标记起始位置和朝向，便于后续重新放车定位。
2. 使用原有遥控器低速、平稳行驶；可先以约 `0.1～0.2 m/s` 的速度试走，确认墙体拼接正常再继续。避免急转、急加速和高速原地自旋。
3. 走遍外围、主通道、房间和转角；门口放慢并补扫遮挡区域。大场地分小圈采集，每完成一片区域就重访已走过的位置。
4. 最后回访起点附近及已观测区域，观察优化轨迹和墙体是否对齐。回到起点有利于闭环，但是否成功以第 4 节状态为准。
5. 用遥控器停车，保持雷达与终端 A 运行；人员离开后补扫其原位置及后方环境，再按第 4 节保存。不要先退出建图程序。

## 4. 回环检查与保存（两种环境通用）

另开已加载环境的终端检查，每项查看后按 Ctrl+C：

```bash
ros2 topic echo /pgo/status
ros2 topic echo /pgo/map_ready --qos-durability transient_local
ros2 topic echo /pgo/static_filter_status --qos-durability transient_local
```

回环需要移动后重访；默认要求时间间隔超过 15 秒、路径长度至少 4 m、关键帧间隔至少 15 帧及连续两次匹配确认。检查回环状态与 RViz 墙体对齐情况，原地等待不能代替闭环。动态人员离开后应补扫其原位置和后方环境。

`/pgo/map_ready` 为 `true` 表示已有可保存的地图快照，不代表回环成功，也不代表场地已经采集完整；还需结合 `/pgo/status` 和地图外观判断。

**车辆停稳，`/pgo/map_ready` 为 `true` 后，在同一终端执行：**

```bash
# 当前实机场地采集用 real；仿真流程改为 sim。每次采集生成新目录。
MAPPING_KIND=real
export MAPPING_DIR="$PWD/maps_output/${MAPPING_KIND}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_DIR/pgo"

ros2 service call /pgo/save_maps interface/srv/SaveMaps \
  "{file_path: '$MAPPING_DIR/pgo', save_patches: true}"
```

返回 **`success: true`** 后再结束建图；若提示等待 committed map，等地图就绪后重试。

```bash
ls -lh "$MAPPING_DIR/pgo/"
cat "$MAPPING_DIR/pgo/map.yaml"
cat "$MAPPING_DIR/pgo/filter_metadata.yaml"
cat "$MAPPING_DIR/pgo/start_pose.env"
xdg-open "$MAPPING_DIR/pgo/map.pgm"
```

输出包括：

| 文件 | 用途 |
|---|---|
| `map.pcd`、`map.pgm`、`map.yaml` | 同一快照的三维地图与二维地图，后续导航成对使用 |
| `patches/`、`poses.txt`、`frame_times.txt` | 原始观测及优化位姿，用于重新投影或离线优化 |
| `start_pose.env` | 地图起始位姿 |
| `dynamic_filter.yaml`、`filter_metadata.yaml` | 动态点过滤参数与结果 |

验收：黑色障碍、白色自由空间、灰色未知；通道应连通，墙体无明显重影，地面没有误成障碍。若过滤状态含 `budget_retained_all`，表示触及预算、保守保留全部点，不能视为已清理完动态点。确认文件与地图后，在终端 A 按 Ctrl+C 结束。

后续可直接使用本次配对的 `map.yaml` 与 `map.pcd`；需要调整高度、分辨率或离线优化时，参考 [README 地图重建流程](../README.md#724-生成可导航且对齐的-pcd二维地图) 和 [HBA 说明](hba_sim_20261015.md)。
