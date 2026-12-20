# 正式导航与测试巡检

仿真、实机三维入口共用 `rm_bnrobot_function/nav_pose` 导航客户端。通过 `patrol_mode` 选择一个目标来源；通过 `patrol_file` 选择该地图的目标文件。地图、PCD 与目标点都使用同一个 map 坐标系，坐标单位为米。

## 启动

默认 `formal`，保留原有比赛决策：

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
# 仿真正式决策
ros2 launch sim_bringup sim_nav_3d_total.launch.py patrol_mode:=formal gui:=true
# 实机正式决策
ros2 launch real_bringup real_nav_3d_total.launch.py patrol_mode:=formal
```

`test` 自动按列表巡检，不要求比赛状态或裁判消息：

```bash
# 仿真测试巡检
ros2 launch sim_bringup sim_nav_3d_total.launch.py patrol_mode:=test gui:=true
# 实机测试巡检，会自动导航；需使用当前场地对应的配对地图和目标文件
ros2 launch real_bringup real_nav_3d_total.launch.py patrol_mode:=test \
  map:=/absolute/path/field.yaml pcd_map:=/absolute/path/field.pcd \
  patrol_file:=/absolute/path/field_test.yaml \
  initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

实机命令中的场地文件和初值需替换为实际值。这里提供的默认配置仅对应 custom_room；沿用此前要求，实机默认地图仍是该仿真地图。

切换另一张地图及其正式决策目标：

```bash
ros2 launch sim_bringup sim_nav_3d_total.launch.py \
  world:=/absolute/path/field.world \
  map:=/absolute/path/field.yaml pcd_map:=/absolute/path/field.pcd \
  patrol_mode:=formal patrol_file:=/absolute/path/field_formal.yaml \
  initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

实机同样支持 `map`、`pcd_map`、`patrol_file`、`patrol_mode` 和初始位置参数。通过 `patrol_file` 显式指定的目标文件可放在任意位置，不需要重新编译；启动时读取，修改已运行节点的文件不会立即生效。默认文件来自 `install/nav_plan/share/nav_plan/config/patrol`，当前构建方式安装的是副本；修改源码中的默认文件后需运行 `colcon build --packages-select nav_plan`，或通过 `patrol_file` 直接指定源码文件，再重新启动。

## 正式目标文件

默认文件：[custom_room.yaml](../src/nav_referee/nav_plan/config/patrol/custom_room.yaml)。示例：

```yaml
nav_plan_node:
  ros__parameters:
    health_threshold: 0.25
    waypoints:
      recovery: [-1.96, -1.85, 0.0]
      occupy: [1.04, -1.85, 0.0]
      attack: [1.04, -1.85, 0.0]
      defend: [-1.96, -1.85, 0.0]
```

比赛未开始不发布目标；比赛进行时按原决策选择占领或补给点，每 5 秒发布。低血量阈值默认 25%。`attack`、`defend` 保留为配置项，原行为树目前未选择这两类点。正式模式不会遍历全部点。

客户端接收 `goal_pose`，转换为 Nav2 `NavigateToPose` action；重复目标不会重启任务。比赛开始后的 `(0,0,0)` 也是合法目标，首次可以正常发送。新决策通过 Nav2 的目标抢占机制替换旧目标；旧结果不覆盖新目标状态。导航失败或拒绝后，等待改变的目标，不无限重试。

[legacy_field.yaml](../src/nav_referee/nav_plan/config/patrol/legacy_field.yaml) 保存原先写在 C++ 中的坐标，仅用于迁移。它尚未验证对应哪个现有场地图，不可直接作为 custom_room 的目标文件。

## 测试目标文件

`patrol_mode:=test` 且未指定文件时，默认选择 [custom_room_test.yaml](../src/nav_referee/nav_plan/config/patrol/custom_room_test.yaml)：

```yaml
nav_to_pose_client:
  ros__parameters:
    goal.frame_id: map
    patrol:
      loop: true
      wait_seconds: 1.0
      point_names: [start, east]
      points:
        start: [-1.96, -1.85, 0.0]
        east: [1.04, -1.85, 0.0]
```

`point_names` 定义顺序，名称对应 `points` 下的 `[x,y,z]`。`loop: true` 到末点后回到首点；`false` 只执行一轮。每个目标收到 Nav2 成功结果后，等待 `wait_seconds` 再发下一个目标，仿真中按仿真秒计时。允许重复坐标和单点循环。

测试模式不启动 `nav_plan_node`，客户端忽略决策目标话题，避免两个来源争抢任务。取消、拒绝或导航失败时停止这一轮，不跳过失败点；重新启动可重新测试。

各坐标必须使用浮点数（如 `0.0`），每个目标必须有三个有限数值。缺少点、坐标格式不正确或空测试路线会导致节点拒绝启动，避免静默沿用旧地图目标。

## 就绪与停止

三维入口客户端等 Nav2 action server 可用、`map→nav_base_link` TF 更新正常以及共享 CAN 仲裁已有新鲜编码帧后再发送目标。仿真和实机使用相同门限。单独启动导航核心时也需要另行启动对应运动仲裁。

受击自旋与导航并行的规则保持一致。`/emergency_stop=true` 停止平移和自旋；它不是取消巡检任务或 Nav2 action 的接口。需要结束自动测试时关闭启动进程；Nav2 自己取消或中止目标时测试序列会停止。

## 验证

- Conda `ros2_env` 编译相关包成功；两边启动参数均公开 `patrol_mode` 与 `patrol_file`。
- [隔离闭环测试](../tools/tests/patrol_client_smoke.py)：实际决策节点、实际导航客户端和模拟 Nav2 action，覆盖两个目标文件、两种时钟、开赛前不移动、首次原点、重复去重、补给切换、测试顺序、单轮结束、循环、暂停时钟和失败停止。
- [Gazebo 巡检测试](../tools/tests/patrol_gazebo_smoke.py)：通过。共享客户端自动发送两个往返目标，Nav2 均返回成功；自旋期间平移约 3.42 m，单轮结束后不再发送目标，测试模式未启动决策发布者。使用实际 FAST-LIO/ICP/Nav2/CAN 编码/Gazebo；测试不直接发送导航 action，CAN 为 dry-run。

日志见 [patrol_client_20261014](../log/patrol_client_20261014)。软件闭环验证不代表此前发现的约 38 cm 到点真值偏差已经修复；Nav2 成功仍需结合车体真值或实车测量判断。实机硬件没有在本次测试中启动。
