#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <vector>
#include <stdexcept>
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rm_interfaces/msg/goal.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "rm_interfaces/srv/configure_patrol.hpp"
#include "rm_interfaces/srv/configure_orbit.hpp"
#include "rm_interfaces/msg/navigation_status.hpp"
#include <set>
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using NavigationAction = nav2_msgs::action::NavigateToPose;
using NavActGoalHandle = rclcpp_action::ClientGoalHandle<NavigationAction>;
using ThroughAction = nav2_msgs::action::NavigateThroughPoses;
using OrbitAction = nav2_msgs::action::FollowPath;
using PathValidation = nav2_msgs::srv::IsPathValid;

// All state is handled by the single-threaded executor. No detached worker can
// outlive this node. Nav2 accepts a new goal as a preemption of the old goal.
class NavToPoseClient : public rclcpp::Node {
  enum class OrbitPhase {Center, Entry, Circling};
  static constexpr double pi = 3.14159265358979323846;
  static constexpr double arc_stride = pi / 2.;
  static constexpr double arc_sweep = 4. * pi / 3.;

public:
  NavToPoseClient() : Node("nav_to_pose_client") {
    require_mapping_ready_ = declare_parameter<bool>("require_mapping_ready", false);
    if (require_mapping_ready_) {
      mapping_sub_ = create_subscription<std_msgs::msg::Bool>("/pgo/map_ready", rclcpp::QoS(10).reliable().transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          if (!msg->data && mapping_ready_) {
            cancelCurrent(); ++revision_;
            if (mode_=="explore" || mode_=="explore_goal") { have_goal_=false;pending_=false; }
            else pending_=have_goal_;
            state_="waiting_mapping";
          }
          if (msg->data && !mapping_ready_) mapping_ready_since_=now().seconds();
          mapping_ready_=msg->data;
        });
    }
    recovery_sub_ = create_subscription<std_msgs::msg::Bool>("/navigation/recovery_active",
      rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if(msg->data==recovering_)return;
        recovering_=msg->data;
        if(recovering_) {
          cancelCurrent();pending_=have_goal_;
          if(!paused_ && !emergency_)state_="recovering";
        } else if(!paused_ && !emergency_) {
          pending_=have_goal_;next_goal_time_=0;state_="waiting";
          dispatch();
        }
        publishStatus();
      });
    require_motion_ready_ = declare_parameter<bool>("require_motion_ready", false);
    auto_retry_aborted_ = declare_parameter<bool>("auto_retry_aborted_goals", false);
    retry_delay_ = declare_parameter<double>("goal_retry_delay", .2);
    if(!std::isfinite(retry_delay_) || retry_delay_<.05 || retry_delay_>60.)
      throw std::invalid_argument("goal_retry_delay must be in [0.05,60] seconds");
    if (require_motion_ready_) {
      motion_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/can_twist/transport_ready", 1, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          have_motion_frame_ = msg->data; last_motion_frame_ = now().seconds();
        });
    }
    quality_required_[0] = declare_parameter<bool>("require_tracking_health", false);
    quality_required_[1] = declare_parameter<bool>("require_registration_health", false);
    for(size_t i=0;i<2;++i) {
      quality_subs_[i] = create_subscription<std_msgs::msg::Bool>(
        i==0 ? "/fastlio2/tracking_ready" : "/localizer/localization_ready", 1,
        [this,i](std_msgs::msg::Bool::ConstSharedPtr msg) {
          quality_ok_[i]=msg->data;quality_time_[i]=now().seconds();
        });
    }
    require_observations_ = declare_parameter<bool>("require_observation_health", false);
    if (require_observations_) {
      for (size_t i=0;i<2;++i) {
        observation_subs_[i] = create_subscription<std_msgs::msg::Bool>(
          i==0 ? "/local_costmap/observation_current" : "/global_costmap/observation_current", 1,
          [this,i](std_msgs::msg::Bool::ConstSharedPtr msg) {
            observation_ok_[i]=msg->data;observation_time_[i]=now().seconds();
          });
      }
    }
    require_localization_ = declare_parameter<bool>("require_localization", false);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    frame_ = declare_parameter<std::string>("goal.frame_id", "map");
    mode_ = declare_parameter<std::string>("patrol.mode", "formal");
    through_behavior_tree_ = declare_parameter<std::string>("through_behavior_tree", "");
    if (mode_ != "formal" && mode_ != "test" && mode_ != "orbit" && mode_ != "explore" && mode_ != "through")
      throw std::invalid_argument("patrol.mode must be formal, test, orbit, through or explore");
    if (mode_ == "orbit") {
      orbit_radius_ = declare_parameter<double>("patrol.orbit_radius", 1.);
      if (frame_ != "map" || !validRadius(orbit_radius_))
        throw std::invalid_argument("Orbit patrol needs the map frame and a radius of 0.75 to 5 m");
    }
    if (mode_ == "test" || mode_ == "orbit" || mode_ == "through") {
      if (mode_ == "test") {
        loop_ = declare_parameter<bool>("patrol.loop", true);
        wait_seconds_ = declare_parameter<double>("patrol.wait_seconds", 1.0);
        if (!std::isfinite(wait_seconds_) || wait_seconds_ < 0 || wait_seconds_ > 3600)
          throw std::invalid_argument("patrol.wait_seconds must be in [0,3600]");
      }
      const auto names = declare_parameter<std::vector<std::string>>("patrol.point_names", std::vector<std::string>{});
      if (names.empty()) throw std::invalid_argument("Patrol requires patrol.point_names");
      if (mode_ == "orbit" && names.size() != 1)
        throw std::invalid_argument("Continuous orbit patrol requires exactly one center");
      if (mode_ == "through" && !validThroughRoute(frame_, names.size()))
        throw std::invalid_argument("Through routes require map-frame waypoints and an installed behavior tree");
      for (const auto& name : names) {
        const auto xyz = declare_parameter<std::vector<double>>("patrol.points." + name, std::vector<double>{});
        if (xyz.size() != 3 || !std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2]))
          throw std::invalid_argument("patrol.points." + name + " must contain finite [x,y,z]");
        rm_interfaces::msg::Goal point;
        point.goal_frame_id = frame_;
        point.goal_x = xyz[0];point.goal_y = xyz[1];point.goal_z = xyz[2];
        points_.push_back(point);
        point_names_.push_back(name);
      }
      if (mode_ == "through") scheduleGoal(points_.back());
      else schedulePoint();
    }
    action_client_ = rclcpp_action::create_client<NavigationAction>(this, "navigate_to_pose");
    through_client_ = rclcpp_action::create_client<ThroughAction>(this, "navigate_through_poses");
    orbit_client_ = rclcpp_action::create_client<OrbitAction>(this, "follow_path");
    path_validation_client_ = create_client<PathValidation>("is_path_valid");
    orbit_plan_pub_ = create_publisher<nav_msgs::msg::Path>("plan", 1);
    auto subscribe_target = [this](const std::string& topic, const std::string& source_mode) {
      return create_subscription<rm_interfaces::msg::Goal>(topic,10,
[this,source_mode](rm_interfaces::msg::Goal::ConstSharedPtr msg) {
        if (mode_ != source_mode && !(source_mode=="explore" && mode_=="explore_goal")) return;
        if (!std::isfinite(msg->goal_x) || !std::isfinite(msg->goal_y) ||
            !std::isfinite(msg->goal_z)) {
          RCLCPP_ERROR(get_logger(), "Ignoring non-finite navigation target");
          return;
        }
        auto goal = *msg;
        if (goal.goal_frame_id.empty()) goal.goal_frame_id = frame_;
        if (have_goal_ && goal.goal_frame_id == desired_.goal_frame_id &&
            goal.goal_x == desired_.goal_x && goal.goal_y == desired_.goal_y &&
            goal.goal_z == desired_.goal_z) return;
        desired_ = goal;
        have_goal_ = true;
        next_goal_time_=0;
        ++revision_;
        pending_ = true;
      });
    };
    target_sub_=subscribe_target("targetPose","formal");
    explore_sub_=subscribe_target("/navigation/exploration_goal","explore");
    intent_pub_ = create_publisher<rm_interfaces::msg::Goal>("/navigation/exploration_target", rclcpp::QoS(1).reliable().transient_local());
    status_pub_ = create_publisher<rm_interfaces::msg::NavigationStatus>("/navigation/client/status", 10);
    configure_srv_ = create_service<rm_interfaces::srv::ConfigurePatrol>("/navigation/client/configure",
      [this](rm_interfaces::srv::ConfigurePatrol::Request::SharedPtr req,
             rm_interfaces::srv::ConfigurePatrol::Response::SharedPtr res) {
        if (req->mode=="orbit") { res->message="请使用 configure_orbit 配置圆周巡检";return; }
        configure(req->mode, *req, *res);
      });
    configure_orbit_srv_ = create_service<rm_interfaces::srv::ConfigureOrbit>("/navigation/client/configure_orbit",
      [this](rm_interfaces::srv::ConfigureOrbit::Request::SharedPtr req,
             rm_interfaces::srv::ConfigureOrbit::Response::SharedPtr res) {
        if (req->frame_id!="map" || !validRadius(req->orbit_radius)) {
          res->message="圆周巡检需要 map 坐标系，半径须在 0.75～5 米内";
          return;
        }
        if (req->points.size()!=1) {
          res->message="请选中一个圆心标记点";
          return;
        }
        configure("orbit", *req, *res);
        if (res->success) orbit_radius_=req->orbit_radius;
      });
    start_srv_ = create_service<std_srvs::srv::Trigger>("/navigation/client/start",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (emergency_) { res->message="请先解除急停";return; }
        if ((mode_=="orbit" || mode_=="through") && !paused_ &&
            (activeGoal() || request_in_flight_ || path_check_)) {
          res->success=true;res->message=statusMessage();return;
        }
        paused_=false;next_goal_time_=0;
        if (mode_=="test" && point_index_>=points_.size()) { point_index_=0;schedulePoint(); }
        if (mode_=="through" && point_index_>=points_.size()) {
          point_index_=0;
          scheduleGoal(points_.back());
        }
        if (have_goal_) { pending_=true;++revision_; }
        state_="waiting";dispatch();publishStatus();res->success=true;res->message=statusMessage();
      });
    pause_srv_ = create_service<std_srvs::srv::Trigger>("/navigation/client/pause",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        cancelCurrent();paused_=true;pending_=have_goal_;state_="paused";
        res->success=true;res->message=isArc() ? "已暂停绕行；继续时接着绕当前标记点" :
          mode_=="through" ? "已暂停；继续时重新规划剩余途经点" : "已请求暂停；继续时重试当前点";
      });
    stop_srv_ = create_service<std_srvs::srv::Trigger>("/navigation/client/stop",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        cancelCurrent();paused_=true;pending_=false;state_="stopped";
        if (mode_=="orbit") {
          orbit_phase_=OrbitPhase::Center;
          orbit_sector_=0;
          desired_=points_.front();
        }
        if (mode_=="through") {
          point_index_=0;
          have_goal_=true;
        }
        res->success=true;res->message="已请求取消导航";
      });
    clear_explore_srv_ = create_service<std_srvs::srv::Trigger>("/navigation/client/clear_exploration_goal",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        if(mode_!="explore" && mode_!="explore_goal") { res->message="当前不是探索模式";return; }
        cancelCurrent();have_goal_=false;pending_=false;state_="waiting";
        res->success=true;res->message="已取消失效探索目标，等待新的前沿";
      });
    emergency_sub_ = create_subscription<std_msgs::msg::Bool>("/emergency_stop",10,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        emergency_=msg->data;
        if (emergency_) { cancelCurrent();paused_=true;pending_=false;state_="emergency"; }
        else if(state_=="emergency") state_="paused";
      });
    status_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() { publishStatus(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { dispatch(); });
    RCLCPP_INFO(get_logger(), "Navigation client ready; awaiting targetPose / NavigateToPose server");
  }

private:
  bool activeGoal() const { return current_handle_ || through_handle_ || orbit_handle_; }
  bool isArc() const {
    return mode_=="orbit" && orbit_phase_==OrbitPhase::Circling;
  }
  static bool validRadius(double radius) {
    return std::isfinite(radius) && radius>=.75 && radius<=5.;
  }
  bool validThroughRoute(const std::string& frame, size_t count) const {
    // NavigateThroughPoses reports its remaining count as int16.
    return !through_behavior_tree_.empty() && frame=="map" && count>=2 &&
      count<=static_cast<size_t>(std::numeric_limits<int16_t>::max());
  }

  bool actionServerReady() const {
    if (mode_=="through") return through_client_->action_server_is_ready();
    if (isArc()) return orbit_client_->action_server_is_ready();
    return action_client_->action_server_is_ready();
  }

  std::string healthFault(std::string *detail = nullptr) const {
    const double time=now().seconds();
    if(require_motion_ready_ && (!have_motion_frame_ || time<last_motion_frame_ || time-last_motion_frame_>.25))
      return "waiting_motion";
    for (size_t i=0; i<2; ++i) {
      if (!quality_required_[i]) continue;
      const double age=time-quality_time_[i];
      const bool stale=age<0. || age>.5;
      if (stale || !quality_ok_[i]) {
        if (detail) {
          *detail=i==0 ? "FAST-LIO 里程计跟踪" : "全局地图配准";
          *detail+=stale ? "状态过期，已停车" : "未就绪，已停车";
        }
        return "waiting_localization";
      }
    }
    if(require_observations_) {
      for(size_t i=0;i<2;++i) if(!observation_ok_[i] || time<observation_time_[i] || time-observation_time_[i]>1.)
        return "waiting_observations";
    }
    return "";
  }
  void dispatch() {
    if(recovering_)return;
    if (paused_ || emergency_) return;
    if (require_mapping_ready_ && (!mapping_ready_ || now().seconds()-mapping_ready_since_<1.0)) {state_="waiting_mapping";return;}
    if (now().nanoseconds() < next_goal_time_) return;
    if ((!pending_ && !orbit_handle_) || (request_in_flight_ && request_revision_ == revision_)) return;
    if (!actionServerReady()) {
      state_="waiting_server";return;
    }
    const auto fault=healthFault();
    if (!fault.empty()) {state_=fault;return;}
    if (require_localization_ || isArc()) {
      try {
        const auto pose = tf_buffer_->lookupTransform(desired_.goal_frame_id, "nav_base_link", tf2::TimePointZero);
        const double age = now().seconds() - pose.header.stamp.sec - pose.header.stamp.nanosec * 1e-9;
        if (age < 0 || age > .5) {state_="waiting_localization";return;}
        if (orbit_handle_) {
          state_="executing";
          if (!pending_) {
            const auto& center = points_.front();
            const double x = pose.transform.translation.x - center.goal_x;
            const double y = pose.transform.translation.y - center.goal_y;
            const double progress = std::fmod(std::atan2(y, x) - orbit_sector_ * arc_stride + 4. * pi, 2. * pi);
            // Replace the path before its endpoint can trigger a zero command.
            // Derive progress from map TF, since Nav2 feedback may use odom.
            if (std::hypot(x, y) >= .5 * orbit_radius_ && progress >= arc_stride &&
                progress <= arc_sweep + .1) {
              nextOrbitArc();
            }
          }
        }
      } catch (const tf2::TransformException&) {state_="waiting_localization";return;}
    }
    if (!pending_) return;
    if (isArc()) {
      dispatchArc();
      return;
    }
    if (mode_=="through") {
      ThroughAction::Goal goal;
      goal.behavior_tree = through_behavior_tree_;
      const auto stamp = now();
      for (size_t i=point_index_; i<points_.size(); ++i) {
        goal.poses.push_back(stampedPose(points_[i], stamp));
      }
      sendGoal<ThroughAction>(through_client_, through_handle_, goal,
        [this](const ThroughAction::Feedback& feedback) {
          distance_remaining_=feedback.distance_remaining;
          if (feedback.number_of_poses_remaining<=0) return;
          const auto remaining=static_cast<size_t>(feedback.number_of_poses_remaining);
          if (remaining<=points_.size()-point_index_) point_index_=points_.size()-remaining;
        });
      return;
    }
    NavigationAction::Goal goal;
    goal.pose = stampedPose(desired_, now());
    sendGoal<NavigationAction>(action_client_, current_handle_, goal,
      [this](const NavigationAction::Feedback& feedback) { distance_remaining_=feedback.distance_remaining; });
  }

  static geometry_msgs::msg::PoseStamped stampedPose(const rm_interfaces::msg::Goal& point,
                                                    const rclcpp::Time& stamp) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = point.goal_frame_id;
    pose.pose.position.x = point.goal_x;
    pose.pose.position.y = point.goal_y;
    pose.pose.position.z = point.goal_z;
    pose.pose.orientation.w = 1.;
    return pose;
  }

  void dispatchArc() {
    if (!path_check_) {
      if (!path_validation_client_->service_is_ready()) {
        state_="waiting_server";
        return;
      }
      const auto& center = points_.front();
      const auto stamp = now();
      const double start_angle = orbit_sector_ * arc_stride;
      const int steps = static_cast<int>(std::ceil(arc_sweep * orbit_radius_ / .04));
      auto request = std::make_shared<PathValidation::Request>();
      auto& path = request->path;
      path.header.frame_id = center.goal_frame_id;
      path.header.stamp = stamp;
      path.poses.reserve(steps + 1);
      for (int step = 0; step <= steps; ++step) {
        auto pose = stampedPose(center, stamp);
        const auto angle = start_angle + arc_sweep * step / steps;
        pose.pose.position.x += orbit_radius_ * std::cos(angle);
        pose.pose.position.y += orbit_radius_ * std::sin(angle);
        path.poses.push_back(pose);
      }
      path.poses.back() = stampedPose(desired_, stamp);
      checked_orbit_path_ = path;
      path_check_.emplace(path_validation_client_->async_send_request(request));
      path_check_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      if (!orbit_handle_) state_="checking_orbit";
      return;
    }
    if (std::chrono::steady_clock::now() >= path_check_deadline_) {
      clearPathCheck();
      state_="waiting_server";
      return;
    }
    if (path_check_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    const bool valid = path_check_->get()->is_valid;
    path_check_.reset();
    if (!valid) {
      blockOrbit();
      return;
    }
    OrbitAction::Goal goal;
    goal.controller_id = "FollowPath";
    orbit_path_ = std::move(checked_orbit_path_);
    goal.path = orbit_path_;
    ++revision_;  // A preempted arc must not clear the replacement action.
    sendGoal<OrbitAction>(orbit_client_, orbit_handle_, goal,
      [this](const OrbitAction::Feedback& feedback) { distance_remaining_=feedback.distance_to_goal; });
  }

  template<class Action, class FeedbackHandler>
  void sendGoal(const typename rclcpp_action::Client<Action>::SharedPtr& client,
                typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr& current,
                const typename Action::Goal& goal, FeedbackHandler on_feedback) {
    using Handle = rclcpp_action::ClientGoalHandle<Action>;
    const auto revision = revision_;
    pending_ = false;
    request_in_flight_ = true;request_revision_=revision;
    state_="sending";
    distance_remaining_=-1.;
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [this, revision, client_ptr=client.get(), &current](
        typename Handle::SharedPtr handle) {
      if (request_revision_ == revision) request_in_flight_ = false;
      if (revision != revision_) {
        // A newer decision arrived while this request was being accepted.
        if (handle) client_ptr->async_cancel_goal(handle);
        return;
      }
      if (handle) {
        current=handle;state_="executing";
        RCLCPP_INFO(get_logger(), "Navigation target accepted");
      } else {
        if (isArc()) blockOrbit();
        else state_="rejected";
        RCLCPP_ERROR(get_logger(), "Navigation target rejected; waiting for a changed target");
      }
    };
    options.feedback_callback = [this,revision,on_feedback](typename Handle::SharedPtr,
        const std::shared_ptr<const typename Action::Feedback> feedback) {
      if (revision==revision_) on_feedback(*feedback);
    };
    options.result_callback = [this, revision, &current](const typename Handle::WrappedResult& result) {
      if (revision != revision_) {
        if (current && current->get_goal_id()==result.goal_id) current.reset();
        return;
      }
      current.reset();
      onResult(result.code);
    };
    RCLCPP_INFO(get_logger(), "Sending target %s: (%.3f, %.3f, %.3f)",
                desired_.goal_frame_id.c_str(), desired_.goal_x, desired_.goal_y, desired_.goal_z);
    client->async_send_goal(goal, options);
  }

  void onResult(rclcpp_action::ResultCode code) {
    const bool exploring=mode_=="explore" || mode_=="explore_goal";
    if (exploring) have_goal_=false;
    if (code == rclcpp_action::ResultCode::SUCCEEDED) {
      state_="complete";
      RCLCPP_INFO(get_logger(), "Navigation target reached");
      if (mode_=="orbit") {
        if (isArc()) {
          // A delayed handoff can let Nav2 reach the current endpoint first.
          // Resume on the pending arc and keep the same center.
          if (!pending_) nextOrbitArc();
          state_="waiting";
        } else if (orbit_phase_==OrbitPhase::Center) {
          orbit_phase_=OrbitPhase::Entry;
          scheduleGoal(pointOnOrbit(0.));
        } else {
          orbit_phase_=OrbitPhase::Circling;
          orbit_sector_=0;
          scheduleGoal(pointOnOrbit(arc_sweep));
        }
      } else if (mode_=="through") {
        if (point_index_+1 < points_.size()) {
          state_="through_incomplete";
          RCLCPP_WARN(get_logger(), "Nav2 ended the route before confirming all via points");
          return;
        }
        point_index_=points_.size();
        have_goal_=false;
      } else if (mode_=="test") {
        ++point_index_;
        if (point_index_==points_.size()) {
          if (!loop_) {
            RCLCPP_INFO(get_logger(), "Patrol complete");
            return;
          }
          point_index_=0;
        }
        next_goal_time_=now().nanoseconds()+static_cast<int64_t>(wait_seconds_*1e9);
        schedulePoint();
      }
    } else if (isArc()) {
      blockOrbit();
      RCLCPP_WARN(get_logger(), "Orbit arc ended with result %d", static_cast<int>(code));
    } else if (code==rclcpp_action::ResultCode::ABORTED && auto_retry_aborted_ &&
               !exploring && have_goal_ && !paused_ && !emergency_) {
      ++revision_;
      pending_=true;distance_remaining_=-1.;state_="retrying";
      next_goal_time_=now().nanoseconds()+static_cast<int64_t>(retry_delay_*1e9);
      RCLCPP_WARN(get_logger(), "Navigation aborted; retrying the same target in %.2f seconds", retry_delay_);
    } else {
      state_="failed";
      RCLCPP_WARN(get_logger(), "Navigation ended with result %d; waiting for a changed target",
                  static_cast<int>(code));
    }
  }

  rm_interfaces::msg::Goal pointOnOrbit(double angle) const {
    auto target = points_.front();
    target.goal_x += orbit_radius_ * std::cos(angle);
    target.goal_y += orbit_radius_ * std::sin(angle);
    return target;
  }
  void nextOrbitArc() {
    orbit_sector_ = (orbit_sector_ + 1) % 4;
    desired_ = pointOnOrbit(orbit_sector_ * arc_stride + arc_sweep);
    pending_=true;
  }
  void blockOrbit() {
    cancelCurrent();
    pending_=false;
    state_="orbit_blocked";
  }
  void schedulePoint() {
    orbit_phase_=OrbitPhase::Center;
    scheduleGoal(points_.at(point_index_));
  }
  void scheduleGoal(const rm_interfaces::msg::Goal& target) {
    desired_ = target;
    have_goal_ = true;
    pending_ = true;
    state_="waiting";
    ++revision_; // Also permits revisiting the same coordinate on another lap.
  }

  void cancelCurrent() {
    ++revision_;
    if (current_handle_) action_client_->async_cancel_goal(current_handle_);
    if (through_handle_) through_client_->async_cancel_goal(through_handle_);
    if (orbit_handle_) orbit_client_->async_cancel_goal(orbit_handle_);
    orbit_handle_.reset();
    clearPathCheck();
    current_handle_.reset();through_handle_.reset();distance_remaining_=-1.;
  }
  void clearPathCheck() {
    if (path_check_) {
      path_validation_client_->remove_pending_request(path_check_->request_id);
      path_check_.reset();
    }
  }
  template<class Request, class Response>
  void configure(const std::string& mode, const Request& req, Response& res) {
    if ((mode!="formal" && mode!="test" && mode!="orbit" && mode!="manual" && mode!="explore" && mode!="explore_goal" && mode!="through") || req.frame_id.empty() ||
        !std::isfinite(req.wait_seconds) || req.wait_seconds<0 || req.wait_seconds>3600 ||
        req.points.size()!=req.point_names.size() ||
        ((mode=="test" || mode=="orbit" || mode=="manual") && req.points.empty())) {
      res.message="模式、坐标系或路线格式不正确";return;
    }
    if(mode=="explore_goal" && (req.points.size()!=1 || req.frame_id!="map")) { res.message="目标探索需要一个 map 坐标系目的地";return; }
    if (mode=="through" && !validThroughRoute(req.frame_id, req.points.size())) {
      res.message=through_behavior_tree_.empty() ? "当前启动配置未加载途经点模式" :
        "途经点模式需要 map 坐标系下至少一个途经点和一个终点（最多 32767 个点）";
      return;
    }
    std::set<std::string> names;
    for(size_t i=0;i<req.points.size();++i) {
      const auto& p=req.points[i];
      if(req.point_names[i].empty() || !names.insert(req.point_names[i]).second ||
         !std::isfinite(p.goal_x) || !std::isfinite(p.goal_y) || !std::isfinite(p.goal_z)) {
        res.message="点名重复或坐标无效";return;
      }
    }
    cancelCurrent();paused_=true;pending_=false;have_goal_=false;
    mode_=mode;frame_=req.frame_id;loop_=req.loop;wait_seconds_=req.wait_seconds;
    orbit_phase_=OrbitPhase::Center;
    orbit_sector_=0;
    point_index_=0;point_names_=req.point_names;points_=req.points;next_goal_time_=0;
    for(auto& p:points_) p.goal_frame_id=frame_;
    if(mode_=="test" || mode_=="orbit" || mode_=="manual") { desired_=points_.front();have_goal_=true; }
    if (mode_=="through") { desired_=points_.back();have_goal_=true; }
    rm_interfaces::msg::Goal intent;
    if(mode_=="explore_goal") intent=points_.front();
    intent_pub_->publish(intent);
    state_="ready";res.success=true;res.message="配置已应用，点击开始后执行";
  }
  std::string statusMessage() const {
    if(state_=="waiting_server" && mode_=="through") return "等待 NavigateThroughPoses 动作服务就绪";
    if(state_=="waiting_server") return isArc() ? "等待 Nav2 控制器和路径检查服务就绪" :
        "等待 NavigateToPose 动作服务就绪";
    if(state_=="waiting_motion") return "CAN 发送失败或通信状态过期，等待底盘恢复";
    if(state_=="waiting_observations") return "局部或全局代价地图观测不可用，等待数据恢复";
    if(state_=="waiting_mapping") return "等待回环地图重建及代价地图更新；旧路径已取消";
    if(state_=="waiting_localization") return "等待有效里程计、全局配准和定位 TF";
    if(state_=="sending") return "正在发送目标，等待 Nav2 接受";
    if(state_=="retrying") return "导航暂时失败，保留原目标并自动重试";
    if(state_=="recovering") return "正在自动脱困，完成后重新规划原目标";
    if(state_=="checking_orbit") return "正在检查圆弧是否可通行";
    if(state_=="orbit_blocked") return "圆弧不可通行或跟踪中断，点击继续可重试";
    if(state_=="through_incomplete") return "控制器已结束，但仍有未确认的途经点；点击继续可重试";
    if(state_=="executing" && mode_=="through") return "正在按顺序通过途经点并前往终点";
    if(state_=="executing" && mode_=="orbit") {
      switch (orbit_phase_) {
        case OrbitPhase::Center: return "正在前往圆心标记点";
        case OrbitPhase::Entry: return "已到标记点，正在前往圆周起点";
        case OrbitPhase::Circling: return "正在绕同一标记点逆时针持续绕行";
      }
    }
    if(state_=="executing") return "正在执行当前导航目标";
    if(state_=="waiting" && !have_goal_ && mode_=="explore_goal") return "目的地探索已启用，等待可达前沿逐段接近目标";
    if(state_=="waiting" && !have_goal_) return mode_=="explore" ?
        "自动探索已启用，等待探索器选择可达前沿；表格标点不参与自动探索" : "已启用正式决策，等待上层目标";
    if(state_=="waiting") return "目标等待执行或巡检停留中";
    if(state_=="failed") return "Nav2 导航失败，请检查规划或控制日志";
    if(state_=="rejected") return "Nav2 拒绝了目标";
    if(state_=="paused") return "任务已暂停";
    if(state_=="stopped") return "任务已取消";
    if(state_=="complete") return "目标已完成";
    if(state_=="emergency") return "急停中，先解除急停再开始";
    return "配置就绪，点击开始执行";
  }
  void publishStatus() {
    rm_interfaces::msg::NavigationStatus status;
    status.mode=mode_;status.state=state_;status.message=statusMessage();status.paused=paused_;
    status.active=activeGoal();status.emergency_stop=emergency_;
    status.point_index=point_index_;status.point_count=points_.size();status.target=desired_;
    if(mode_=="formal") {
      for(size_t i=0;i<points_.size();++i) {
        if(std::abs(points_[i].goal_x-desired_.goal_x)<1e-6 &&
           std::abs(points_[i].goal_y-desired_.goal_y)<1e-6 &&
           std::abs(points_[i].goal_z-desired_.goal_z)<1e-6) {
          status.point_name=point_names_[i];status.point_index=i;break;
        }
      }
    } else if(mode_=="explore" || mode_=="explore_goal") status.point_name="exploration";
    else if(point_index_<point_names_.size()) status.point_name=point_names_[point_index_];
    status.distance_remaining=distance_remaining_;
    if(!paused_ && !emergency_ && (pending_ || activeGoal() || request_in_flight_ || recovering_)) {
      std::string detail;
      const auto fault=healthFault(&detail);
      if(!fault.empty()) {
        status.state=fault;status.distance_remaining=-1.;
        status.message=fault=="waiting_motion" ? "CAN 发送失败或通信状态过期，已停车" :
          fault=="waiting_localization" ? detail :
          "局部或全局代价地图观测异常，已停车，禁止自动脱困";
      }
    }
    status_pub_->publish(status);
    if (orbit_handle_ && status.state=="executing") {
      // Keep path visualization and the existing recovery monitor current.
      orbit_path_.header.stamp=now();
      orbit_plan_pub_->publish(orbit_path_);
    }
  }
  bool recovering_=false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr recovery_sub_;
  std::string state_{"waiting"};
  bool paused_{false}, emergency_{false};
  bool require_mapping_ready_{false}, mapping_ready_{false};
  double mapping_ready_since_{0};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mapping_sub_;
  double distance_remaining_{-1};
  std::vector<std::string> point_names_;
  NavActGoalHandle::SharedPtr current_handle_;
  rclcpp_action::ClientGoalHandle<ThroughAction>::SharedPtr through_handle_;
  rclcpp_action::ClientGoalHandle<OrbitAction>::SharedPtr orbit_handle_;
  nav_msgs::msg::Path orbit_path_;
  nav_msgs::msg::Path checked_orbit_path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr orbit_plan_pub_;
  rclcpp::Client<PathValidation>::SharedPtr path_validation_client_;
  std::optional<rclcpp::Client<PathValidation>::FutureAndRequestId> path_check_;
  std::chrono::steady_clock::time_point path_check_deadline_;
  OrbitPhase orbit_phase_{OrbitPhase::Center};
  unsigned orbit_sector_{0};
  double orbit_radius_{1.};
  rclcpp::Publisher<rm_interfaces::msg::NavigationStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<rm_interfaces::msg::Goal>::SharedPtr intent_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_;
  rclcpp::Service<rm_interfaces::srv::ConfigurePatrol>::SharedPtr configure_srv_;
  rclcpp::Service<rm_interfaces::srv::ConfigureOrbit>::SharedPtr configure_orbit_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_,pause_srv_,stop_srv_,clear_explore_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  bool require_motion_ready_{false}, have_motion_frame_{false};
  bool auto_retry_aborted_{false};
  double retry_delay_{.2};
  double last_motion_frame_{0};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_sub_;
  bool require_observations_{false};
  bool observation_ok_[2]{false,false};
  double observation_time_[2]{0.,0.};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr observation_subs_[2];
  bool quality_required_[2]{false,false}, quality_ok_[2]{false,false};
  double quality_time_[2]{0.,0.};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr quality_subs_[2];
  bool require_localization_{false};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string mode_;
  std::string through_behavior_tree_;
  bool loop_{true};
  double wait_seconds_{1.0};
  size_t point_index_{0};
  int64_t next_goal_time_{0};
  std::vector<rm_interfaces::msg::Goal> points_;
  std::string frame_;
  rm_interfaces::msg::Goal desired_;
  bool have_goal_{false}, pending_{false}, request_in_flight_{false};
  uint64_t request_revision_{0};
  uint64_t revision_{0};
  rclcpp_action::Client<NavigationAction>::SharedPtr action_client_;
  rclcpp_action::Client<ThroughAction>::SharedPtr through_client_;
  rclcpp_action::Client<OrbitAction>::SharedPtr orbit_client_;
  rclcpp::Subscription<rm_interfaces::msg::Goal>::SharedPtr target_sub_,explore_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavToPoseClient>());
  rclcpp::shutdown();
  return 0;
}
