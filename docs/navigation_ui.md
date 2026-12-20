# VECTOR 导航工作站

![晨空主题与双雷达任务编辑](station/morning_edit.png)

晨空主题采用天蓝、云白和樱粉。猫耳领航员在空任务栏提示标点，加入航点后缩至标题旁。蓝线表示全局路径，玫红线表示历史轨迹。急停始终为红色。

[主界面](station/morning_main.png) · [紧凑布局](station/morning_compact.png) · [三维点云](station/morning_cloud.png) · [诊断](station/morning_diagnostic.png)

在已构建的工作区中打开终端，运行以下命令。默认启动先验地图、双雷达、快速避障和 Qt 客户端。Gazebo 在后台运行，RViz 默认关闭。脚本自动激活 `ros2_env` 并加载 ROS 2 Humble。若 Conda 安装在其他目录，设置 `CONDA_BASE` 指向安装根目录。

```bash
cd /home/mage/navigation/nav_rm_dualRadar
./start_nav_client.sh
```

| 其他入口 | 用途 |
|---|---|
| `./start_nav_client.sh explore` | 启动在线建图探索仿真 |
| `./start_nav_client.sh attach-sim` | 仅连接正在运行的本机先验仿真 |
| `./start_nav_client.sh attach-sim -p navigation_mode:=explore` | 仅连接本机在线探索仿真 |
| `./start_nav_client.sh attach-real` | 连接已有实机导航，沿用当前 ROS 网络配置，不启动驱动 |

仿真默认使用本机 ROS 域 185 和 Gazebo 端口 11685，已设置的 ROS_DOMAIN_ID 和 GAZEBO_MASTER_URI 优先。附加时应保证域和发现配置一致。默认一次只启动一套仿真。导航初始化需要时间，请等待定位和导航就绪。关闭独立窗口后，后端任务仍可能继续执行。

## 第一次巡航

1. 选择多点巡航，按 A 后依次点击可通行区域。拖动编号调整坐标，在左侧重排目标。将起点作为最后一个目标即可返航。
2. 用右侧图层检查雷达和代价地图。虚线连接的是任务顺序，蓝线是全局规划路径，玫红线是行驶历史。绿色箭头表示运动方向，全向底盘的朝向可能与它不同。
3. 应用配置会暂停任务。直接点击开始导航也会先应用修改。暂停保留当前目标，取消终止当前任务。保存 YAML 与应用配置相互独立。
4. 急停按钮或窗口内 F12 发布软件急停。确认解除后仍需手动继续。界面显示导航端状态，无法确认电机物理停转。断连时应使用硬件急停。

## 地图与诊断

- 滚轮围绕指针缩放，右键拖动旋转，按 M 测距，Esc 返回平移。F 显示工作区，Shift+F 查看全图。
- Ctrl+1 和 Ctrl+2 分别切换任务栏和状态栏，F11 切换沉浸显示，L 展开日志，Ctrl+O 和 Ctrl+S 读写任务文件。
- 切换 3D 后可查看点云和简化底盘，使用高度过滤检查障碍。图层可分别开关主副雷达。局部规划线依赖后端发布。速度来自里程计，快速避障标记反映启动配置。
- 先验模式下先暂停，再用初始位姿工具从车体位置向前拖出朝向，确认后请求 GICP 重定位。
- 探索模式下可标注未知目的地。在诊断页检查 PGO 状态并保存地图快照，输出路径位于建图节点所在主机。

此前深色版的功能验收记录包括 [巡航](station/north.png) · [受击自旋](station/spin.png) · [急停](station/emergency.png) · [在线探索](station/explore.png)

## 目标执行方式

**正式决策**：打开 nav_plan_node 格式的配置，四个固定名称为 recovery、occupy、attack、defend。应用时先暂停客户端，再更新原决策节点的目标与血量阈值，最后启用正式目标输入。若启动时使用 `patrol_mode:=test`，正式决策节点没有启动；界面会提示需要以 formal 方式启动导航。正式决策仍需要裁判比赛状态，不会自动遍历四个点。

**多点巡航**：对应原测试巡检模式，打开 nav_to_pose_client 格式的 YAML。目标顺序由列表顺序决定，可循环或单轮执行、设置到点等待秒数；失败或拒绝后不会自动跳过目标。

**单点导航**：选中一行，应用配置，再点击开始。只提交该行，其他行不参与；客户端忽略正式决策目标。

模式选择和列表编辑只改变界面草稿，应用后才改变执行配置。文件保存和运行中应用是两个独立动作；默认 install 副本不会因保存源码文件自动更新。界面直接读取用户选择的文件，因此不需要通过重新编译应用该文件。

已有地图模式的地图切换仍使用现有启动的 map / pcd_map / world 参数；此界面不在线替换定位地图。所有目标需与当前 map 坐标系一致。定位状态显示 TF 是否新鲜，不代表 ICP 匹配质量已经经过完整评估。

**自动探索**：需通过 `navigation_mode:=explore` 启动在线建图链路。无需目标列表，界面显示探索状态，支持暂停和手动接管；应用配置不自动开始。详见 [自主探索说明](mapless_exploration.md)。

## 控制接口

| 接口 | 类型 | 作用 |
|---|---|---|
| /navigation/client/status | rm_interfaces/msg/NavigationStatus | 模式、任务状态、当前目标、剩余距离 |
| /navigation/client/configure | rm_interfaces/srv/ConfigurePatrol | 校验并加载模式和目标；加载后暂停 |
| /navigation/client/start | std_srvs/srv/Trigger | 开始／继续 |
| /navigation/client/pause | std_srvs/srv/Trigger | 暂停，保留当前点 |
| /navigation/client/stop | std_srvs/srv/Trigger | 取消任务 |
| /navigation/decision/configure | rm_interfaces/srv/ConfigurePatrol | 更新正式决策目标和血量阈值 |
| /emergency_stop | std_msgs/msg/Bool | 软件急停请求 |

## 验证

[仿真集成测试](../src/rm_bnrobot_function/test/station_sim.py) 使用安装后的 Qt 客户端，涉及移动仿真车、增删场景障碍和模拟受击。仅在独立的本机 Gazebo 测试域运行，禁止连接实车。先用 `./start_nav_client.sh sim use_ui:=false` 启动测试环境，再在同一工作区的另一终端运行以下命令，两个终端的域需一致。

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=185 QT_QPA_PLATFORM=offscreen python src/rm_bnrobot_function/test/station_sim.py
```

结果保存在 `log/ui_check/`。本次六点仿真巡航约 26.72 m，终点相对出发位置偏差约 2.8 cm。新增圆柱最小估算间隙仅 4.4 cm，实车部署前需独立核验车体包络、制动距离和传感器外参。
