#include <cmath>
#include <sstream>

#include "nav2_core/exceptions.hpp"
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace real_bringup
{
// Navfn searches a square around an obstructed goal. Also enforce the same
// tolerance as a Euclidean endpoint distance before the path reaches Nav2.
class EndpointCheckedNavfn : public nav2_navfn_planner::NavfnPlanner
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    if (!std::isfinite(tolerance_) || tolerance_ < 0.) {
      throw nav2_core::PlannerException("Planner tolerance must be finite and nonnegative");
    }
    auto path = nav2_navfn_planner::NavfnPlanner::createPlan(start, goal);
    if (path.poses.empty()) {return path;}
    if (path.header.frame_id != goal.header.frame_id) {
      throw nav2_core::PlannerException("Path and goal frames differ during endpoint check");
    }
    const auto & end = path.poses.back().pose.position;
    const double distance = std::hypot(end.x - goal.pose.position.x, end.y - goal.pose.position.y);
    if (!std::isfinite(distance) || distance > tolerance_ + 1e-9) {
      std::ostringstream message;
      message << "Path endpoint is " << distance << " m from requested goal; limit is "
              << tolerance_ << " m. Rejecting approximate goal outside endpoint tolerance";
      throw nav2_core::PlannerException(message.str());
    }
    return path;
  }
};
}  // namespace real_bringup

PLUGINLIB_EXPORT_CLASS(real_bringup::EndpointCheckedNavfn, nav2_core::GlobalPlanner)
