# 两台 MID-360 直连，无需交换机

本方案假定第二台也是 Livox MID-360。默认实机入口仍启动一台雷达。独立入口
[dual_mid360.launch.py](../real_bringup/launch/dual_mid360.launch.py) 只运行两个采集进程，不启动导航或 CAN。
双雷达导航使用左右镜像安装。两台雷达 x 轴朝前，光心离地 0.33018 m，左侧 y 为 +0.22157 m、roll 为 −0.7854 rad，右侧 y 为 −0.22157 m、roll 为 +0.7854 rad。
主雷达提供定位，两台雷达共同避障。仿真默认开启，实机默认关闭。

## 接线与地址

本机现有有线口为 `enp108s0`。增加一个 USB 3.0 千兆以太网适配器或使用空闲的第二网口，
每个口用网线直连一台雷达，两台雷达各自按设备要求供电。网卡不提供雷达电源。

| 链路 | 主机静态 IPv4 | 雷达 IPv4 | 独立配置 |
| --- | --- | --- | --- |
| 主雷达，沿用原配置 | 192.168.1.5/24 | 192.168.1.154 | [mid360_primary.json](../real_bringup/config/mid360_primary.json) |
| 副雷达，示例 | 192.168.2.5/24 | 192.168.2.155 | [mid360_secondary.json](../real_bringup/config/mid360_secondary.json) |

1. 先单接副雷达，按其当前 IP 配置临时同网段地址，用 Livox Viewer 2 将副雷达设为目标静态 IP，掩码 255.255.255.0。JSON 不会修改设备 IP。
2. 给两个专用网口分别设置上表地址，不设置默认网关。用 `ip -br addr` 确认网卡名和地址，检查 Wi-Fi、VPN 等没有占用相同网段。若有冲突，换用空闲网段。
3. 每份 JSON 的 `host_net_info[0].host_ip` 对应本机网口，`lidar_ip[0]` 和 `lidar_configs[0].ip` 都对应同一台雷达。保留设备端口。修改源码配置后重建 `real_bringup`，或通过 `primary_config:=/绝对路径/主.json`、`secondary_config:=/绝对路径/副.json` 直接传入。
4. 以下两条路由应分别显示不同的 `dev` 和正确的 `src`。退出 Viewer 和其他 Livox 驱动，避免重复控制设备。

```bash
ip route get 192.168.1.154
ip route get 192.168.2.155
```

## 静止采集验收

在新终端加载当前工作区。其他终端执行 ROS 命令前也要加载同一环境。

```bash
cd /home/mage/navigation/nav_rm_dualRadar
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch real_bringup dual_mid360.launch.py
```

每个进程只绑定一台雷达，使用独立的 IP 列表和 ROS 命名空间。点云发布频率设为 10 Hz。
驱动按实例填写 IMU 的帧名。帧名用于区分两台传感器，精确的雷达与 IMU 内参、外参仍需在算法中处理。

| 数据 | 主雷达 | 副雷达 |
| --- | --- | --- |
| 点云 | `/livox/lidar`，CustomMsg | `/secondary/livox/lidar`，PointCloud2 |
| IMU | `/livox/imu` | `/secondary/livox/imu` |
| 帧名 | `livox_frame` | `livox_secondary_frame` |

```bash
ros2 topic list -t
ros2 topic info -v /livox/imu
ros2 topic info -v /secondary/livox/imu
ros2 topic hz /livox/lidar
# Ctrl+C 结束上一项，再检查副雷达
ros2 topic hz /secondary/livox/lidar
```

确认四个话题各只有一个发布者，IMU 持续更新。可在 RViz 中将 Fixed Frame 设为
`livox_secondary_frame` 单独观察副点云。静止断开副雷达，确认主雷达数据不中断，再恢复连接。
## 双雷达导航

先在[仿真场景](../sim_bringup/README.md)中检查两路扫描。实机尚未验收，启用前需实测两侧安装角、光心和时差，确认重叠墙面一致，检查转动时的重影、底盘遮挡和断流停车。确认两个网口和驱动配置后选择一种方式启动。

```bash
# 已在另一终端运行 dual_mid360.launch.py 时复用两个独立驱动
bash start_real_prior_nav.sh dual_lidar:=true start_lidar:=false
# 或停止独立驱动，由实机入口一并启动两台雷达
bash start_real_prior_nav.sh dual_lidar:=true
```

单雷达回退时先停止双雷达入口和独立驱动，然后运行 `bash start_real_prior_nav.sh dual_lidar:=false`。
实机驱动 JSON 内的安装外参保持为零，由 URDF 表达安装变换，避免重复应用。

| 观测源 | 数据 | 清除射线起点 | 标记 | 清除 |
| --- | --- | --- | --- | --- |
| `/scan` | LaserScan | mid360 | 是 | 是 |
| `/clearing_cloud` | PointCloud2 | mid360 | 否 | 是 |
| `/scan_secondary` | LaserScan | mid360_secondary | 是 | 是 |
| `/clearing_cloud_secondary` | PointCloud2 | mid360_secondary | 否 | 是 |

[导航启动文件](../real_bringup/launch/navigation_3d_core.launch.py) 在双雷达模式下从两张代价地图各自的主观测源复制参数，追加副观测源，保留全局静态地图 Max 叠加。
可用 `ros2 param get /local_costmap/local_costmap obstacle_layer.observation_sources` 检查运行值。
[投影节点](../real_bringup/scripts/accumulated_scan.py) 分别剔除车体、拟合地面并计算清除射线。
Gazebo 一帧在同一姿态采样。实机副点云有 Livox 逐点纳秒时间戳时，按首尾平面里程计插值补偿，无法替代高速运动时的精确硬件同步与实车验证。
[运动适配器](../real_bringup/scripts/spin_navigation_adapter.py) 用 odom 对齐两路扫描供贴墙、自旋和脱困检查使用。
两帧时差超过 0.2 s 时不更新配对，最近配对中较早的扫描达到 0.5 s 时下发零速并撤销自旋许可。
FAST-LIO、重定位和建图仍只使用主雷达数据。副雷达的 IMU 仅供实机诊断。

配置可参阅 [Livox ROS Driver 2 多网卡示例](https://github.com/Livox-SDK/livox_ros_driver2#4-config-file)
和 [Livox SDK2 网络字段定义](https://github.com/Livox-SDK/Livox-SDK2#4-config-file)。
