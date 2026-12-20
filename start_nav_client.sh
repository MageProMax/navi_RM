#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
mode="${1:-sim}"
if (( $# )); then shift; fi
case "$mode" in
  sim|explore|attach-sim)
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-185}"
    export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11685}"
    export GAZEBO_MODEL_DATABASE_URI="" OPENBLAS_NUM_THREADS=1
    ;;
  attach-real) ;;
  *) echo "用法  $0 [sim|explore|attach-sim|attach-real] [ROS 参数...]" >&2; exit 2 ;;
esac
if ! declare -F conda >/dev/null; then
  source "${CONDA_BASE:-$HOME/anaconda3}/etc/profile.d/conda.sh"
fi
conda activate ros2_env
if [[ "$mode" == sim ]]; then
  exec bash start_sim_prior_nav.sh dual_lidar:=true fast_avoidance:=true use_rviz:=false "$@"
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
if [[ "$mode" == explore ]]; then
  exec ros2 launch sim_bringup sim_nav_3d_total.launch.py navigation_mode:=explore use_ui:=true gui:=false use_rviz:=false dual_lidar:=true "$@"
fi
sim_time=false
if [[ "$mode" == attach-sim ]]; then sim_time=true; fi
exec ros2 run rm_bnrobot_function nav_client_ui.py --ros-args -p use_sim_time:="$sim_time" -p ui_start_empty:=true "$@"
