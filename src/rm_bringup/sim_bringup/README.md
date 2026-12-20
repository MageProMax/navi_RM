# 当前实机先验导航的仿真复刻

默认对应根目录 `start_real_prior_nav.sh` 使用的
`maps_output/20261110_152945/obstacle_band`，不使用旧的 custom_room 场景。

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
colcon build --packages-select ros2_livox_simulation rm_bnrobot_sim real_bringup rm_bnrobot_nav sim_bringup
source install/setup.bash
ros2 run sim_bringup start_sim_prior_nav.sh gui:=true
```

也可以直接执行 `bash src/rm_bringup/sim_bringup/scripts/start_sim_prior_nav.sh`。
默认打开 RViz 和空目标列表的导航界面，与实机相同：点击开始后按表格顺序
执行全部目标一遍，默认不循环。选中行仅用于编辑；需要只去某一行时选择
“单点导航 · 仅执行选中行”。
`gui:=true` 打开 Gazebo；后台运行加 `use_rviz:=false use_ui:=false`。
所有尾部 `name:=value` 参数会转发给启动文件。

生成器把 PCD 按 5 cm 体素化，仅导出外露三角面作为 Gazebo 的可见和碰撞几何，
并添加 z=0 的水平地板。地图元数据中的拟合平面仅用于定位扫描的高度裁剪，
不能据此推断场地有真实坡面。PCD、PGM、地图原点、
高度元数据和起点文件保持原样；产物存于地图目录下的 `simulation/`。
`manifest.json` 记录输入与产物 SHA-256，文件变化后自动重建。
`NAV_MAP_DIR=/absolute/path/to/map` 可更换配套地图目录，需包含相同文件；
`NAV_SIM_DIR=/absolute/path/to/output` 可另选生成目录。

共用链路为：模拟 MID360 CustomMsg/IMU → FAST-LIO → 高度裁剪 GICP →
Nav2 / MPPI → 导航参考系转换、近墙保护与恢复 → CAN 仲裁与 0x120 编码 →
仿真桥解码 → Gazebo 底盘。Gazebo `/odom` 只用于验收真值，不作为导航定位输入。
仿真使用 `/clock`，CAN 为 dry-run，不启动实机雷达或 USB-CAN。
全局障碍层使用 `combination_method: 1`（Max），实时射线只能清除动态障碍层
自身的占用，不能清除先验地图中的障碍及其膨胀圈；实机使用同一策略。

仿真入口透传 `param_file`、`lio_config`、`rviz_config_file`、`use_nav_plan` 和
`ui_start_empty`，默认与实机使用同一份 `real_nav2_params_3d.yaml`。
LIO 参数只保留仿真静止接触振动的加速度离散阈值差异：实机 0.05 g、仿真 0.15 g。

仿真避障扫描读取 `/fastlio2/navigation_cloud`：保留点云的姿态水平化，
高度以当前车体为参考，不叠加 LIO 相对初始化时刻的高度变化。
定位仍读取原来的 `/fastlio2/body_cloud`，三维坐标与 TF 的对应关系保持原样。
`obstacle_cloud_topic` 参数可选择避障点云；实机入口默认仍使用原话题。
2026-11-12 的只读采样中，原始雷达地面接近 z=0，原 `body_cloud` 中地面
截距约为 0.14 m，导致受 0.08 m 偏移约束的地面拟合失败，并产生地面障碍。
这次修改不扩大地面过滤高度或改变障碍高度区间。

## 双雷达避障验收

`sim_nav_3d_total.launch.py` 及 `start_sim_prior_nav.sh` 默认使用 `dual_lidar:=true`。
传入 `dual_lidar:=false` 会同时关闭副传感器、投影和副观测源，运动检查随之切回单雷达。
Gazebo 中有两套独立的 MID-360 射线。FAST-LIO 只读取左侧点云和 IMU。
右侧点云从 `/secondary/livox/lidar` 转到 `base_link` 再过滤。
RViz 中 `Primary scan` 为青色，`Secondary scan` 为橙色。

在已加载 ros2_env 和 ROS 工作区的项目根目录执行

```bash
python src/rm_bringup/sim_bringup/test/real_prior_sim_smoke.py --dual-obstacle
```

可加 `--visual` 同时观察 Gazebo 和 RViz。脚本会自行启动仿真，无须提前启动导航。
它校验镜像 TF、两套扫描和清除话题、局部与全局四个观测源以及仿真 CAN。
然后在 (0.22, -1.56) m 生成半径 0.21 m、高 0.36 m 的圆柱，要求停车阶段只有副扫描命中，
两张地图都出现障碍。移除后等待两张图清除，再放回圆柱，发送 (0.45, -2.95) m 目标。
用 Gazebo 真值逐帧计算圆柱到实际朝向矩形底盘的间隙，要求超过 2 cm，验证到达和急停。
结果写到 `log/dual_avoidance/result.json`，包含 `dual_obstacle.truth_track_xy` 轨迹及最小间隙。
这个测试固定使用复刻场地和目标，不能搭配 `--goal` 或其他地图。

## 中场绕圈并返航

在项目根目录激活 `ros2_env`，加载 ROS 和当前工作区后运行

```bash
python src/rm_bringup/sim_bringup/test/real_prior_sim_smoke.py --center-loop --visual
```

此模式自动开启双雷达、快速避障和仿真 CAN。Gazebo 在复刻场地生成五根高 0.48 m 的圆柱，
其中三根位于中间通道，两根位于入口和下方转弯处。小车经下方入口，沿左侧上行，
绕过顶部后沿右侧下行，再经入口返回初始位置。各段由 Nav2 规划，两次经过入口使用同一目标。
圆柱只存在于本次仿真，先验地图保持不变。坐标和路线见 [center_loop.py](test/center_loop.py)。

RViz 的绿色轨迹来自 Gazebo 真值，仅用于显示。去掉 `--visual` 可无界面运行。
任务会检查车辆绕中部三根圆柱各顺时针一圈、车身与五根圆柱的最小间隙、回程误差及急停，
随后退出。默认结果文件为 `log/center_loop/result.json`，其中
`center_loop.trajectory_txyyaw` 依次记录仿真时间、x、y 和偏航角。
如需保留多次记录，用 `--output-dir` 分别指定输出目录。

## 快速绕障对照

从项目根目录运行下列四组仿真。脚本依次执行，每次自动启动和退出 Gazebo。

```bash
test_script=src/rm_bringup/sim_bringup/test/real_prior_sim_smoke.py
python "$test_script" --dual-obstacle
python "$test_script" --dual-obstacle --fast-avoidance
python "$test_script" --dual-obstacle --late-obstacle
python "$test_script" --dual-obstacle --late-obstacle --fast-avoidance
```

`--late-obstacle` 等车身中心越过 y = −0.40 m 才请求放回圆柱。圆柱随后保持静止。
`spawn_ack_xy` 记录 Gazebo 确认放置时的车身坐标。各组输出目录依次为
`log/dual_avoidance`、`log/dual_avoidance_fast`、`log/dual_avoidance_late` 和
`log/dual_avoidance_late_fast`。重复实验可用 `--output-dir` 指定新目录。

`result.json` 的 `dual_obstacle.passage` 统计 y 从 −0.50 到 −2.55 m 的通过时间、实际路程、
平均合速度、低于 0.25 m/s 的时长及三处速度指令的均值。测速使用 Gazebo 真值和仿真时间，
以两端的过线时刻插值，排除起步和到站刹车。`approach` 统计 −0.50 至 −0.96 m，
`near` 统计圆柱中心前后各 0.60 m。`min_clearance_m` 是整个绕行过程中采样到的最小车身间隙。
`speed_samples` 按 `speed_columns` 标注的顺序记录仿真时间和三个话题最近收到的指令合速度，
与 `truth_track_xy` 一一对应。

快速模式的[参数文件](../real_bringup/config/fast_avoidance.yaml)只覆盖部分设置。
全局代价地图以 5 Hz 更新，行为树以 3 Hz 请求重规划。全局和局部膨胀层都提前计入障碍代价，
MPPI 增大横纵向采样范围，更重视沿路径推进，允许适度偏离路径。请同时比较速度和间隙。
修改参数后用 `colcon build --packages-select real_bringup` 重建并重新加载工作区。

## 原单雷达验收

下面的回归测试显式关闭双雷达。

```bash
python src/rm_bringup/sim_bringup/test/real_prior_sim_smoke.py
```

脚本自行启动无界面仿真，默认隔离到 ROS 域 211 和 Gazebo 端口 11511；
可用 `ROS_DOMAIN_ID`、`GAZEBO_MASTER_URI` 环境变量指定其他空闲域与端口。
请先停止占用相同测试域/端口的进程。脚本结束会清理自己启动的进程组。
它通过界面共用的 `/navigation/client/configure` 和 `/navigation/client/start`
接口发送三段目标，检查：

- LiDAR、IMU、FAST-LIO、GICP 注册扫描、障碍扫描、清除点云和编码 CAN 帧均有数据。
- 关键 Nav2 生命周期节点 active，实际参数与实机配置一致，CAN dry-run。
- 启用同一实机 PCD、高度裁剪、GICP 后端及 0.5 秒累积。
- 每段客户端完成，真实车体到点误差小于 0.35 m，定位与真值误差小于 0.20 m。
- 第二段受击后自旋约 10 秒仿真时间，同时平移超过 0.3 m。
- 急停后真实编码帧速度为零，车体不继续移动。
- 原始地图等输入文件的校验值不变。

结果和节点日志在 `log/real_prior_sim/`，失败也保存 `result.json`。
`--output-dir` 可另选目录，重复 `--goal X Y` 可指定目标路线。
测试输出记录每段目标的定位位置、真值位置及误差；失败不会放宽门限。
快速几何与链路检查也注册到了 CTest：

```bash
colcon test --packages-select sim_bringup --ctest-args -R 'real_prior_sim_geometry|sim_real_navigation_contract' --output-on-failure
colcon test-result --test-result-base build/sim_bringup --verbose
```

这是根据已记录障碍高度带生成的近似场景。点云以外的环境、真实逐点采样、
轮滑、MCU 动力学和硬件延迟不在验收范围；仿真通过仍需实车对照。
地图起点临近墙壁，所以先平移离墙，再验收受击自旋的安全包络。

复刻期间还修正了 Livox 仿真插件的量程初始化：原来的自定义 `Init()`
未调用 Gazebo 基类，最小/最大量程保留为 0/1000，ODE 射线却从 0.1 m
开始，因此返回距离少算 0.1 m，无回波射线也可能被当成有效返回。
现在由基类初始化量程，再用 CSV 扫描模式替换规则射线网格。
命中机器人自身碰撞体的射线记为遮挡并输出无效距离，防止仿真接触造成的
微小车体倾斜让边缘越过水平自体过滤框而误触发近墙保护。外部碰撞体的距离和
软件保护门限保持原有处理。
