#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "pluginlib/class_loader.hpp"

void require(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

int main(int argc, char ** argv)
{
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  require(domain && std::stoi(domain) >= 100, "Use an isolated ROS_DOMAIN_ID >= 100");
  rclcpp::init(argc, argv);
  {
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("endpoint_test_map");
    map->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    require(map->configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      "Costmap configure failed");
    auto grid = map->getCostmap();
    grid->resizeMap(100, 100, .05, 0., 0.);
    auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("endpoint_test_planner");
    for (const auto & name : {"bounded", "original"}) {
      parent->declare_parameter(std::string(name) + ".tolerance", .2);
      parent->declare_parameter(std::string(name) + ".use_astar", true);
    }
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
    auto bounded = loader.createSharedInstance("real_bringup::EndpointCheckedNavfn");
    nav2_navfn_planner::NavfnPlanner original;
    bounded->configure(parent, "bounded", map->getTfBuffer(), map);
    original.configure(parent, "original", map->getTfBuffer(), map);
    bounded->activate();
    original.activate();
    geometry_msgs::msg::PoseStamped start, goal;
    start.header.frame_id = goal.header.frame_id = "map";
    start.pose.orientation.w = goal.pose.orientation.w = 1.;
    start.pose.position.x = start.pose.position.y = 1.025;
    goal.pose.position.x = goal.pose.position.y = 3.025;
    auto fill = [&](double obstacle_radius) {
        for (unsigned int y = 0; y < 100; ++y) {
          for (unsigned int x = 0; x < 100; ++x) {
            double wx, wy;
            grid->mapToWorld(x, y, wx, wy);
            grid->setCost(x, y, std::hypot(wx - goal.pose.position.x,
                wy - goal.pose.position.y) <= obstacle_radius ? 254 : 0);
          }
        }
      };
    auto distance = [&](const nav_msgs::msg::Path & path) {
        require(!path.poses.empty(), "Expected a nonempty path");
        const auto & end = path.poses.back().pose.position;
        return std::hypot(end.x - goal.pose.position.x, end.y - goal.pose.position.y);
      };
    fill(-1.);
    require(distance(bounded->createPlan(start, goal)) < 1e-9, "Free goal was not reached exactly");
    std::cout << "PASS reachable goal ends exactly at requested point\n";
    fill(.10);
    const double near_distance = distance(bounded->createPlan(start, goal));
    require(near_distance > 0. && near_distance <= .2 + 1e-9,
      "Nearby reachable endpoint was not accepted");
    std::cout << "PASS obstructed goal accepts reachable endpoint at " << near_distance << " m\n";
    fill(.225);
    const double original_distance = distance(original.createPlan(start, goal));
    require(original_distance > .2, "Test map did not reproduce diagonal tolerance loophole");
    bool rejected = false;
    try {bounded->createPlan(start, goal);} catch (const nav2_core::PlannerException & ex) {
      rejected = std::string(ex.what()).find("Path endpoint is") != std::string::npos;
      std::cout << ex.what() << '\n';
    }
    require(rejected, "Planner accepted an endpoint more than 0.2 m from goal");
    std::cout << "PASS rejected original Navfn diagonal endpoint at " << original_distance << " m\n";
    fill(.4);
    bool unavailable = false;
    try {unavailable = bounded->createPlan(start, goal).poses.empty();}
    catch (const nav2_core::PlannerException &) {unavailable = true;}
    require(unavailable, "Planner returned a path when all nearby endpoints are blocked");
    std::cout << "PASS fully blocked goal fails planning\n";
    bounded->deactivate(); original.deactivate();
    bounded->cleanup(); original.cleanup();
    map->cleanup();
  }
  rclcpp::shutdown();
}
