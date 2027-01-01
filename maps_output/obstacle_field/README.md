# 六桶室内场地 · 合成地图试定位

围挡内角左下为原点，向右 +X，向远端 +Y。内宽 7.45 m、长 9.43 m，围挡高 0.73 m。PGM 每格 1 cm，外围 10 cm 是占用边界。六个桶均保留，外径按 15 cm、高 53 cm。假设 C 的距离量至桶中心，交错横差 1 m、纵差 6 m。

| 桶 | X (m) | Y (m) |
|---|---:|---:|
| A | 1.47 | 7.38 |
| B | 3.47 | 7.38 |
| C | 5.47 | 7.38 |
| D | 2.47 | 1.38 |
| E | 4.47 | 1.38 |
| F | 6.47 | 1.38 |

起点在 F 右侧，与桶中心同排。建议 base_link 中心距右围挡内沿 45 cm、距近端围挡内沿 138 cm，车头垂直指向远端，即 (7.00, 1.38, π/2)。位置为建议摆放值，按实测修正 start_pose.env。检查围挡支脚和桶底座。

点云为平地假设下连续竖直围挡及理想圆锥的 XYZI 采样，保留离地 0.10–0.73 m，强度为占位值。未建模围挡缝隙、底座、桌椅及外部墙柱。六桶均已写入静态地图，不能以此证明新障碍检测。围挡中心对称，桶位交错，核查车头朝向及位置以排除定位翻转。

## 小电脑首次静止检查

在已编译的工作空间根目录加载 ROS 2 Humble 和 install/setup.bash。确认没有其他导航或底盘控制进程在运行，保持底盘不使能。若雷达未启动，先在单独终端运行 `ros2 launch livox_ros_driver2 msg_MID360_launch.py`。确认雷达和 IMU 数据正常后执行以下命令。此入口按 PR #7 不启动 CAN 仲裁器。

~~~bash
D="$PWD/maps_output/obstacle_field"
source "$D/start_pose.env"
ros2 launch real_bringup real_nav_3d.launch.py navigation_mode:=prior use_nav_plan:=false use_rviz:=true localizer_backend:=gicp map:="$D/map.yaml" pcd_map:="$D/map.pcd" initial_pose_x:="$NAV_INITIAL_X" initial_pose_y:="$NAV_INITIAL_Y" initial_pose_yaw:="$NAV_INITIAL_YAW" rviz_config_file:="$D/nav_filtered.rviz"
~~~

静止等待 IMU 初始化，检查 RViz 中蓝色先验与橙色实时点云的围挡和桶位置是否重合。用 `ros2 run tf2_ros tf2_echo map base_link` 核对车体位置与朝向。若明显错配，先核对距离、桶底和围挡；仍无法稳定定位则采集现场点云。首次检查无需发送导航目标。
