#include <cmath>
#include "nav2_core/progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace real_bringup
{
// Physical displacement is not a timeout condition in competition: external
// contact may hold the chassis while its path and measurements remain valid.
// Collision checks, goal checking and observation/transport gates remain active.
class ContinuousProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &) override {}
  void reset() override {}
  bool check(geometry_msgs::msg::PoseStamped & pose) override
  {
    const auto & p = pose.pose.position;
    const auto & q = pose.pose.orientation;
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
           q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w > 1e-12;
  }
};
}  // namespace real_bringup

PLUGINLIB_EXPORT_CLASS(real_bringup::ContinuousProgressChecker, nav2_core::ProgressChecker)
