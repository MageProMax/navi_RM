#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <thread>
#include "real_bringup/observed_obstacle_layer.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using namespace std::chrono_literals;
void require(bool ok, const char * reason)
{
  if (!ok) {throw std::runtime_error(reason);}
}

int main(int argc, char ** argv)
{
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  require(domain && std::stoi(domain) >= 100, "Use an isolated ROS_DOMAIN_ID >= 100");
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("observation_test", "");
    node->declare_parameter("track_unknown_space", false);
    node->declare_parameter("transform_tolerance", .05);
    node->declare_parameter("obstacles.observation_sources", "cloud");
    node->declare_parameter("obstacles.cloud.topic", "/test_cloud");
    node->declare_parameter("obstacles.cloud.data_type", "PointCloud2");
    node->declare_parameter("obstacles.cloud.sensor_frame", "lidar");
    node->declare_parameter("obstacles.cloud.marking", true);
    node->declare_parameter("obstacles.cloud.clearing", true);
    node->declare_parameter("obstacles.cloud.expected_update_rate", .3);
    node->declare_parameter("obstacles.cloud.max_obstacle_height", 2.);
    node->declare_parameter("obstacles.cloud.obstacle_max_range", 8.);
    node->declare_parameter("obstacles.cloud.raytrace_max_range", 8.);
    nav2_costmap_2d::LayeredCostmap map("map", false, false);
    map.resizeMap(100, 100, .1, -5., -5.);
    tf2_ros::Buffer tf(node->get_clock());
    // Costmap2DROS owns a dedicated TF listener in production. Transforms are
    // inserted synchronously here before each map update.
    tf.setUsingDedicatedThread(true);
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto layer = std::make_shared<real_bringup::ObservedObstacleLayer>();
    map.addPlugin(layer);
    layer->initialize(&map, "obstacles", &tf, node, group);
    layer->activate();
    auto sender = std::make_shared<rclcpp::Node>("observation_test_sender");
    auto pub = sender->create_publisher<sensor_msgs::msg::PointCloud2>("/test_cloud", rclcpp::SensorDataQoS());
    bool health = false;
    int reports = 0;
    auto health_sub = sender->create_subscription<std_msgs::msg::Bool>(
      "/observation_current", 1, [&](std_msgs::msg::Bool::ConstSharedPtr msg) {
        health = msg->data; ++reports;
      });
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node->get_node_base_interface());
    exec.add_node(sender);
    auto spin = [&](std::chrono::milliseconds duration) {
        const auto end = std::chrono::steady_clock::now() + duration;
        do {exec.spin_some(); std::this_thread::sleep_for(2ms);} while (std::chrono::steady_clock::now() < end);
      };
    auto update = [&]() {map.updateMap(0., 0., 0.); spin(10ms);};
    auto send = [&](double x, double age = 0., bool empty = false) {
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.frame_id = "base_link";
        cloud.header.stamp = node->now() - rclcpp::Duration::from_seconds(age);
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz"); modifier.resize(empty ? 0 : 1);
        if (!empty) {
          sensor_msgs::PointCloud2Iterator<float> px(cloud, "x"), py(cloud, "y"), pz(cloud, "z");
          *px = x; *py = 0.; *pz = .2;
        }
        pub->publish(cloud); spin(40ms);
      };
    auto transform = [&](const char * parent, const char * child, bool fixed) {
        geometry_msgs::msg::TransformStamped t;
        t.header.frame_id = parent; t.child_frame_id = child;
        t.header.stamp = node->now() + rclcpp::Duration::from_seconds(.01);
        t.transform.rotation.w = 1.;
        require(tf.setTransform(t, "test", fixed), "TF insertion failed");
      };
    spin(300ms);
    update();
    require(!layer->isCurrent() && !health, "No observations incorrectly reported healthy");
    send(2.);
    update();
    require(!layer->isCurrent(), "Missing TF did not block cloud");
    transform("map", "base_link", true);
    update();
    require(!layer->isCurrent(), "Missing physical sensor origin TF was ignored");
    transform("base_link", "lidar", true);
    update();
    require(layer->isCurrent() && health, "Queued cloud did not recover after TF arrived");
    unsigned int mx, my;
    map.getCostmap()->worldToMap(2., 0., mx, my);
    require(map.getCostmap()->getCost(mx, my) == 254, "Real obstacle was not marked");
    send(3.); update();
    require(map.getCostmap()->getCost(mx, my) == 0, "New measured ray did not clear old obstacle");
    map.getCostmap()->worldToMap(3., 0., mx, my);
    require(map.getCostmap()->getCost(mx, my) == 254, "New obstacle not marked");
    send(0., 0., true); update();
    require(layer->isCurrent() && health, "Empty measurement incorrectly declared stale");
    require(map.getCostmap()->getCost(mx, my) == 254, "Empty cloud fabricated a clearing ray");
    spin(550ms); update();
    require(!layer->isCurrent() && !health, "Stopped source remained healthy");
    send(4., 2.); update();
    require(!layer->isCurrent(), "Old replayed cloud refreshed observation status");
    layer->reset(); update();
    require(!layer->isCurrent(), "Map reset fabricated fresh observations");
    send(3.); update();
    require(layer->isCurrent() && health, "Fresh cloud did not recover after reset");
    layer->deactivate(); spin(20ms);
    require(!health, "Deactivation did not publish unhealthy");
    send(1.); layer->activate(); update();
    require(!layer->isCurrent(), "Reactivation replayed an old cloud");
    send(3.); update();
    require(layer->isCurrent(), "Lifecycle reactivation broke cloud reception");
    require(reports > 5, "Observation health heartbeat missing");
    layer->deactivate();
    std::cout << "PASS TF delay, sensor origin, marking/clearing, outage, replay, reset and lifecycle\n";
  }
  rclcpp::shutdown();
}
