#!/usr/bin/env bash
# 从已有配对地图启动实机先验导航；先激活 ros2_env。
set -eo pipefail

WORKSPACE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
MAPS=(
  '20261121_215624/obstacle_band'
  '20261110_152945/obstacle_band'
)

list_maps() {
  for i in "${!MAPS[@]}"; do
    printf '%d  maps_output/%s\n' "$((i + 1))" "${MAPS[i]}"
  done
}

# Explicitly select the calibrated competition settings before the map ID.
MOTION=()
MAP_ID=2
if [[ "${1-}" == --tuned ]]; then
  shift
  MAP_ID=1
  MOTION=(spin_enabled:=true spin_continuous:=true can_linear_limit:=2.0 nav_linear_velocity_scale:=6.0)
fi
case "${1-}" in
  --list) list_maps; exit 0 ;;
  [12]) MAP_ID="$1"; shift ;;
  ''|-*|*:=*) ;;  # 继续支持省略编号时直接传 ROS 启动参数。
  *)
    printf '无效的地图编号 %s。可选地图为\n' "$1" >&2
    list_maps >&2
    exit 2
    ;;
esac

MAP_DIR="$WORKSPACE_DIR/maps_output/${MAPS[MAP_ID - 1]}"
for file in map.yaml map.pgm map.pcd start_pose.env height_filter_metadata.json nav_filtered.rviz; do
  if [[ ! -s "$MAP_DIR/$file" ]]; then
    printf '地图 %s 缺少文件 %s\n' "$MAP_ID" "$MAP_DIR/$file" >&2
    exit 1
  fi
done

printf '地图 %s  %s\n' "$MAP_ID" "$MAP_DIR"
cd "$WORKSPACE_DIR"
source /opt/ros/humble/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"
source "$MAP_DIR/start_pose.env"

exec ros2 launch real_bringup real_nav_3d_total.launch.py \
  navigation_mode:=prior flat_ground_constraint:=true \
  start_lidar:=true use_rviz:=true use_ui:=true ui_start_empty:=true \
  use_nav_plan:=false patrol_mode:=formal \
  "${MOTION[@]}" \
  localizer_backend:=gicp localizer_accumulation_seconds:=0.5 \
  map:="$MAP_DIR/map.yaml" pcd_map:="$MAP_DIR/map.pcd" \
  initial_pose_x:="$NAV_INITIAL_X" initial_pose_y:="$NAV_INITIAL_Y" initial_pose_yaw:="$NAV_INITIAL_YAW" \
  model:="$WORKSPACE_DIR/src/rm_bnrobot_sim/urdf/bngu_sentinel/bnbot_real.xacro" \
  lio_config:="$WORKSPACE_DIR/src/rm_lio/FASTLIO2_ROS2/fastlio2/config/lio.yaml" \
  param_file:="$WORKSPACE_DIR/src/rm_bringup/real_bringup/config/real_nav2_params_3d.yaml" \
  rviz_config_file:="$MAP_DIR/nav_filtered.rviz" \
  "$@"
