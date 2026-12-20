#pragma once

#include <deque>
#include <mutex>
#include <variant>
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace real_bringup
{
// Queue both scans and clearing clouds with plain subscriptions. Projection
// and bounded TF retries run on the map thread, outside receive callbacks.
class ObservedObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;

private:
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Scan = sensor_msgs::msg::LaserScan;
  using Measurement = std::variant<Cloud::ConstSharedPtr, Scan::ConstSharedPtr>;
  struct Source
  {
    std::string name;
    std::string sensor_frame;
    bool valid_inf = false;
    std::shared_ptr<nav2_costmap_2d::ObservationBuffer> buffer;
    std::deque<Measurement> pending;
    double accepted_stamp = -1.;
    uint64_t received = 0, accepted = 0, dropped = 0, tf_wait = 0, rejected = 0;
  };
  void enqueue(size_t index, Measurement message);
  void clearPending();
  std::mutex pending_mutex_;
  std::vector<Source> clouds_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  bool accepting_ = false;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr health_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;
  double max_cloud_age_ = .5;
};
}  // namespace real_bringup
