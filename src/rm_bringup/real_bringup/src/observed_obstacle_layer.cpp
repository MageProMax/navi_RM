#include "real_bringup/observed_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <optional>
#include "pluginlib/class_list_macros.hpp"

namespace real_bringup
{
void ObservedObstacleLayer::onInitialize()
{
  ObstacleLayer::onInitialize();
  auto node = node_.lock();
  declareParameter("max_cloud_age", rclcpp::ParameterValue(.5));
  node->get_parameter(name_ + ".max_cloud_age", max_cloud_age_);
  if (!std::isfinite(max_cloud_age_) || max_cloud_age_ <= 0.) {
    throw std::runtime_error("max_cloud_age must be finite and positive");
  }
  health_pub_ = node->create_publisher<std_msgs::msg::Bool>("observation_current", 1);
  diagnostics_pub_ = node->create_publisher<std_msgs::msg::String>("observation_diagnostics", 1);
  std::istringstream names(node->get_parameter(name_ + ".observation_sources").as_string());
  std::string source;
  size_t index = 0;
  while (names >> source) {
    const auto type = node->get_parameter(name_ + "." + source + ".data_type").as_string();
    if (type != "PointCloud2" && type != "LaserScan") {
      throw std::runtime_error("ObservedObstacleLayer supports PointCloud2 and LaserScan only");
    }
    // Replace BOTH upstream filters with plain subscriptions. Subscriber
    // callbacks only enqueue; all projection and TF work runs on map updates.
    std::string topic;
    if (type == "PointCloud2") {
      auto sub = std::dynamic_pointer_cast<message_filters::Subscriber<
        Cloud, rclcpp_lifecycle::LifecycleNode>>(observation_subscribers_.at(index));
      if (!sub) {throw std::runtime_error("PointCloud2 subscriber type mismatch");}
      topic = sub->getTopic();
    } else {
      auto sub = std::dynamic_pointer_cast<message_filters::Subscriber<
        Scan, rclcpp_lifecycle::LifecycleNode>>(observation_subscribers_.at(index));
      if (!sub) {throw std::runtime_error("LaserScan subscriber type mismatch");}
      topic = sub->getTopic();
    }
    observation_notifiers_.at(index).reset();
    observation_subscribers_.at(index)->unsubscribe();
    observation_subscribers_.at(index).reset();
    const size_t queue_index = clouds_.size();
    Source entry;
    entry.name = source;
    entry.sensor_frame = node->get_parameter(name_ + "." + source + ".sensor_frame").as_string();
    entry.buffer = observation_buffers_.at(index);
    if (type == "LaserScan") {
      entry.valid_inf = node->get_parameter(name_ + "." + source + ".inf_is_valid").as_bool();
    }
    clouds_.push_back(std::move(entry));
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    if (type == "PointCloud2") {
      subscriptions_.push_back(node->create_subscription<Cloud>(topic, rclcpp::SensorDataQoS(),
        [this, queue_index](Cloud::ConstSharedPtr msg) {enqueue(queue_index, msg);}, options));
    } else {
      subscriptions_.push_back(node->create_subscription<Scan>(topic, rclcpp::SensorDataQoS(),
        [this, queue_index](Scan::ConstSharedPtr msg) {enqueue(queue_index, msg);}, options));
    }
    ++index;
  }
  observation_notifiers_.clear();
  current_ = false;
}

void ObservedObstacleLayer::enqueue(size_t index, Measurement message)
{
  std::lock_guard<std::mutex> lock(pending_mutex_);
  if (!accepting_) {return;}
  auto & source = clouds_.at(index);
  ++source.received;
  source.pending.push_back(std::move(message));
  while (source.pending.size() > 10) {source.pending.pop_front(); ++source.dropped;}
}

void ObservedObstacleLayer::clearPending()
{
  std::lock_guard<std::mutex> lock(pending_mutex_);
  for (auto & source : clouds_) {
    source.pending.clear();
    source.accepted_stamp = -1.;
  }
  current_ = false;
}

void ObservedObstacleLayer::activate()
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  clearPending();
  {
    std::lock_guard<std::mutex> queue_lock(pending_mutex_);
    accepting_ = true;
  }
  health_pub_->on_activate();
  diagnostics_pub_->on_activate();
  ObstacleLayer::activate();
  current_ = false;
}

void ObservedObstacleLayer::deactivate()
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  {
    std::lock_guard<std::mutex> queue_lock(pending_mutex_);
    accepting_ = false;
  }
  ObstacleLayer::deactivate();
  clearPending();
  std_msgs::msg::Bool status;
  health_pub_->publish(status);
  health_pub_->on_deactivate();
  diagnostics_pub_->on_deactivate();
}

void ObservedObstacleLayer::reset()
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  ObstacleLayer::reset();
  clearPending();
  // Clearing a map is not receipt of a fresh measurement.
  was_reset_ = false;
}

void ObservedObstacleLayer::updateBounds(
  double x, double y, double yaw, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  const double now = clock_->now().seconds();
  bool fresh = true;
  std::ostringstream details;
  details << "{\"sources\":[";
  bool first = true;
  for (auto & source : clouds_) {
    if (source.accepted_stamp > now + .05) {source.accepted_stamp = -1.;}
    std::optional<Measurement> ready;
    auto header = [](const Measurement & msg) -> const std_msgs::msg::Header & {
        return std::visit([](const auto & p) -> const std_msgs::msg::Header & {return p->header;}, msg);
      };
    {
      std::lock_guard<std::mutex> queue_lock(pending_mutex_);
      for (auto it = source.pending.begin(); it != source.pending.end();) {
        const auto & h = header(*it);
        const rclcpp::Time stamp(h.stamp);
        const double age = now - stamp.seconds();
        if (age < -.05 || age > max_cloud_age_ || stamp.seconds() <= source.accepted_stamp) {
          it = source.pending.erase(it); ++source.dropped;
          continue;
        }
        const std::string origin = source.sensor_frame.empty() ? h.frame_id : source.sensor_frame;
        auto end_stamp = stamp;
        if (const auto scan = std::get_if<Scan::ConstSharedPtr>(&*it)) {
          const double duration = (*scan)->ranges.empty() ? 0. :
            ((*scan)->ranges.size()-1) * static_cast<double>((*scan)->time_increment);
          if (!std::isfinite(duration) || duration < 0.) {
            it = source.pending.erase(it); ++source.dropped; continue;
          }
          end_stamp = stamp + rclcpp::Duration::from_seconds(duration);
        }
        if (tf_->canTransform(global_frame_, h.frame_id, stamp) &&
          tf_->canTransform(global_frame_, origin, stamp) &&
          tf_->canTransform(global_frame_, h.frame_id, end_stamp))
        {
          if (!ready || stamp > rclcpp::Time(header(*ready).stamp)) {ready = *it;}
          it = source.pending.erase(it);
        } else {
          ++source.tf_wait; ++it;
        }
      }
    }
    if (ready) {
      std::lock_guard<nav2_costmap_2d::ObservationBuffer> buffer_lock(*source.buffer);
      if (const auto cloud = std::get_if<Cloud::ConstSharedPtr>(&*ready)) {
        source.buffer->bufferCloud(**cloud);
      } else {
        const auto scan = std::get<Scan::ConstSharedPtr>(*ready);
        if (source.valid_inf) {laserScanValidInfCallback(scan, source.buffer);}
        else {laserScanCallback(scan, source.buffer);}
      }
      bool accepted = false;
      std::vector<nav2_costmap_2d::Observation> observations;
      source.buffer->getObservations(observations);
      for (const auto & observation : observations) {
        if (observation.cloud_->header.stamp == header(*ready).stamp) {
          source.accepted_stamp = rclcpp::Time(header(*ready).stamp).seconds();
          accepted = true; ++source.accepted; break;
        }
      }
      if (!accepted) {++source.rejected;}
    }
    const double age = source.accepted_stamp < 0. ? -1. : now - source.accepted_stamp;
    fresh = fresh && source.accepted_stamp >= 0. && age >= -.05 && age <= max_cloud_age_;
    {
      std::lock_guard<std::mutex> queue_lock(pending_mutex_);
      if (!first) {details << ",";}
      first = false;
      details << "{\"source\":\"" << source.name << "\",\"received\":" << source.received
              << ",\"accepted\":" << source.accepted << ",\"pending\":" << source.pending.size()
              << ",\"dropped\":" << source.dropped << ",\"tf_wait\":" << source.tf_wait
              << ",\"rejected\":" << source.rejected << ",\"age\":" << age << "}";
    }
  }
  ObstacleLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
  current_ = enabled_ && current_ && fresh;
  std_msgs::msg::Bool status;
  status.data = current_;
  health_pub_->publish(status);
  details << "],\"current\":" << (current_ ? "true" : "false") << "}";
  std_msgs::msg::String diagnostics;
  diagnostics.data = details.str();
  diagnostics_pub_->publish(diagnostics);
  if (!current_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "Obstacle observations unavailable: %s", diagnostics.data.c_str());
  }
}

void ObservedObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  // Upstream reset recovery may otherwise force current_=true in updateCosts.
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  was_reset_ = false;
  ObstacleLayer::updateCosts(master, min_i, min_j, max_i, max_j);
}
}  // namespace real_bringup

PLUGINLIB_EXPORT_CLASS(real_bringup::ObservedObstacleLayer, nav2_costmap_2d::Layer)
