# 哨兵小电脑 Codex 交接 · 四桶绕行

场地已铺好，尚未建图。队员提供的障碍桶外径为 15 cm，高度按 53 cm 记录。确认底座、配重是否超出直径。小电脑负责现场采集、定位验证和后续路线调试。当前分支只新增本文，基于团队 BNGU_2027 的 94a5f62。

## 先核对小电脑环境

先读本机工作区说明，检查 git status -sb、git log -1、ROS 2 环境、ros2 pkg prefix real_bringup、雷达与 IMU 数据。记录实际部署分支与安装目录。保留现场修改和 CAN 配置，可用 git show 只读查看本文，无须切换运行分支。现场操作员负责遥控与急停，建图阶段只启动遥控建图入口。

- 此基线的 src/rm_bnrobot_sim/urdf/bngu_sentinel/bnbot_real.xacro 与 src/rm_bringup/real_bringup/scripts/robot_geometry.py 使用 580.5 × 580.5 mm，real_nav2_params_3d.yaml 的轮廓为 620.5 × 620.5 mm。另一分支 feature/socketcan-bridge 的 02a4ea3 使用 633 × 526 mm。核对实车最外沿、中心偏移和实际加载参数后再算净空。
- 此基线的 start_real_prior_nav.sh 默认使用旧场地地图并开启持续自旋。不要直接用它跑新场地。首次固定朝向测试显式关闭 spin_enabled 和 spin_continuous，核实实际生效。检查现场 CAN 后端，不照搬另一分支的接口名。

## 第一次现场任务

1. 标记起点车体中心和朝向，拍下场地。记录四桶中心、起终点、两侧可用空间及底座最大宽度。示意图横向 6 m、相邻桶纵向 1 m。起终点纵向偏移按现场测量，不从示意图像素推算。
2. 在已编译的工作空间根目录加载本机环境。以下按 ROS 2 Humble 给出。

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch real_bringup mapping_3d.launch.py backend:=real use_rviz:=true
~~~

3. 起点静止至少 5 秒，确认里程计正常。遥控慢走全程，从两侧观察每个桶，覆盖墙面等固定结构并返回起点形成回环。停车，保持建图运行。另开终端，在同一根目录加载同一环境。

~~~bash
ros2 topic echo /pgo/map_ready --qos-durability transient_local --once
~~~

4. 确认 data 为 true 后保存。每次使用新目录，记录终端输出路径。

~~~bash
MAPPING_DIR="$PWD/maps_output/slalom_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_DIR/pgo"
echo "$MAPPING_DIR"
ros2 service call /pgo/save_maps interface/srv/SaveMaps \
  "{file_path: '$MAPPING_DIR/pgo', save_patches: true}"
ls -lh "$MAPPING_DIR/pgo"
~~~

5. 检查 success、map.yaml、map.pgm、map.pcd、start_pose.env 和关键帧。对照点云、二维图和现场，检查四桶是否漏检、墙面是否重影、回到起点是否漂移。桶太细时先检查多视角点云和高度过滤，再决定是否补采。不要假定原始导出已包含 height_filter_metadata.json 和 nav_filtered.rviz。对照本机定位器与启动入口确认所需文件，禁止套用旧场地地面参数。

第一轮向队员汇报实际版本、地图目录、RViz 截图、四桶可见性、起点复位情况和缺失信息。保留原始地图，不默认上传点云。

## 路线与验收

按原图从左下出发，向右经 A 右外侧折返，向左经 B 左外侧折返，向右经 C 右外侧折返，向左经 D 左外侧折返，最后向右到终点。左右均按示意图看。六个地面标记包含起终点和四桶，桶中心不能作为导航目标。

在同一 map 坐标系记录实测点。先验证起点重定位，再按每桶入弯、外侧、出弯布置辅助点。检查整段车体扫过的区域，考虑底座半径、车体朝向、跟踪误差和边界。先低速单弯，再完整跑，不碰桶、不抄近路后再优化用时。

基线 src/rm_bnrobot_function/src/station/layout.py 提供“连续途经点”模式，src/rm_bnrobot_function/src/nav_pose.cpp 使用 NavigateThroughPoses。优先复用 through，单次不循环。若部署版仅支持 test，先用逐点模式验路线。途经点不能保证严格贴合虚线，检查规划路径和实车轨迹再调整。保留原有代码、注释及旧地图，优先独立场地配置。

必做录像展示六个标记及 6 m、1 m 的测量依据，全程显示秒表，原速连续记录起点至终点并填写 XX.XX s。选做录像同步展示同一次实车运动和 RViz 的地图、定位、障碍物、规划路径及实际轨迹。用现场话题列表确认数据来源，区分里程计轨迹和 map 下的定位轨迹。
