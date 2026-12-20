#include <mutex>
#include <vector>
#include <queue>
#include <memory>
#include <iostream>
#include <chrono>
#include <cmath>
#include <cstring>
#include <atomic>
#include <initializer_list>
#include <std_msgs/msg/bool.hpp>
#include "map_builder/sensor_buffer.h"
#include "map_builder/sensor_clock.h"
#include "map_builder/reinitialization.h"
// #include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "utils.h"
#include "map_builder/commons.h"
#include "map_builder/map_builder.h"

#include <pcl_conversions/pcl_conversions.h>
#include "tf2_ros/transform_broadcaster.h"
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>
#include <std_msgs/msg/string.hpp>
#include <sstream>
#include <iomanip>
#include "map_builder/planar_projection.h"

using namespace std::chrono_literals;
struct NodeConfig
{
    std::string imu_topic = "/livox/imu";
    std::string lidar_topic = "/livox/lidar";
    std::string body_frame = "base_link";
    std::string body_cloud_frame = "base_link";
    std::string world_frame = "odom";
    bool print_time_cost = false;
    bool host_wall_timestamps = false;
    // Pose of the Mid-360 IMU in base_link:
    // p_base = r_bi * p_imu + t_bi.
    M3D r_bi = M3D::Identity();
    V3D t_bi = V3D::Zero();
};
struct StateData
{
    std::mutex sensor_mutex;
    SensorBuffer sensors;
    SensorClock sensor_clock;
    nav_msgs::msg::Path path;
};

class LIONode : public rclcpp::Node
{
public:
    LIONode() : Node("lio_node")
    {
        RCLCPP_INFO(this->get_logger(), "LIO Node Started");
        loadParameters();
        m_node_config.host_wall_timestamps = m_node_config.host_wall_timestamps &&
            !get_parameter("use_sim_time").as_bool();
        m_flat_ground_enabled = declare_parameter<bool>("flat_ground_constraint", false);
        if (m_flat_ground_enabled && !m_builder_config.gravity_align) {
            throw std::invalid_argument("Flat ground constraint requires gravity_align");
        }

        // Receive sensors independently from the relatively expensive mapping
        // callback so that IMU samples are not dropped while a scan is updated.
        m_imu_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_lidar_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_processing_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions sensor_options;
        sensor_options.callback_group = m_imu_cb_group;
        m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
            m_node_config.imu_topic, rclcpp::SensorDataQoS().keep_last(200),
            std::bind(&LIONode::imuCB, this, std::placeholders::_1), sensor_options);
        sensor_options.callback_group = m_lidar_cb_group;
        m_lidar_sub = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            m_node_config.lidar_topic, rclcpp::SensorDataQoS().keep_last(3),
            std::bind(&LIONode::lidarCB, this, std::placeholders::_1), sensor_options);

        m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 5);
        m_navigation_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("navigation_cloud", 10);
        m_cloud_chassis_pub = this->create_publisher<geometry_msgs::msg::TransformStamped>(
            "cloud_chassis_transform", 10);
        if (m_flat_ground_enabled) {
            m_ground_reference_pub = this->create_publisher<geometry_msgs::msg::PointStamped>(
                "ground_reference", 10);
        }
        m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 5);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("lio_path", 5);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", 5);
        m_max_output_age = declare_parameter<double>("max_output_age", .30);
        m_max_sync_gap = declare_parameter<double>("max_sync_gap", .5);
        m_max_imu_bridge_time = declare_parameter<double>("max_imu_bridge_time", 1.0);
        m_max_tracking_speed = declare_parameter<double>("max_tracking_speed", 3.0);
        const auto pending = declare_parameter<int>("max_pending_scans", 3);
        m_state_data.sensors.max_scan_age = declare_parameter<double>("max_scan_queue_age", .25);
        if (pending < 1 || pending > 20 || !std::isfinite(m_max_output_age) || m_max_output_age <= 0 ||
            !std::isfinite(m_max_sync_gap) || m_max_sync_gap <= 0 ||
            !std::isfinite(m_max_imu_bridge_time) || m_max_imu_bridge_time <= 0 ||
            !std::isfinite(m_max_tracking_speed) || m_max_tracking_speed <= 0 ||
            !std::isfinite(m_state_data.sensors.max_scan_age) || m_state_data.sensors.max_scan_age <= 0)
            throw std::invalid_argument("Invalid LIO timing/queue limits");
        m_state_data.sensors.max_scans = static_cast<size_t>(pending);
        m_health_pub = create_publisher<std_msgs::msg::Bool>("tracking_ready", 1);
        m_health_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_health_timer = create_wall_timer(50ms, [this]() {
            const double age = get_clock()->now().seconds()-m_last_good_stamp.load();
            std_msgs::msg::Bool msg; msg.data = age >= -.05 && age <= m_max_output_age;
            m_health_pub->publish(msg);
        }, m_health_group);
        m_tracking_pub = this->create_publisher<std_msgs::msg::String>("tracking_status", 10);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        m_state_data.path.poses.clear();
        m_state_data.path.header.frame_id = m_node_config.world_frame;

        resetBuilder();
        m_timer = this->create_wall_timer(
            20ms, std::bind(&LIONode::timerCB, this), m_processing_cb_group);
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);

        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_node_config.imu_topic = config["imu_topic"].as<std::string>();
        m_node_config.lidar_topic = config["lidar_topic"].as<std::string>();
        m_node_config.body_frame = config["body_frame"].as<std::string>();
        m_node_config.body_cloud_frame = config["body_cloud_frame"].as<std::string>();
        m_node_config.world_frame = config["world_frame"].as<std::string>();
        m_node_config.print_time_cost = config["print_time_cost"].as<bool>();
        m_node_config.host_wall_timestamps = config["host_wall_timestamps"].as<bool>(false);
        std::vector<double> t_bi_vec = config["t_bi"].as<std::vector<double>>();
        std::vector<double> r_bi_vec = config["r_bi"].as<std::vector<double>>();
        m_node_config.t_bi << t_bi_vec[0], t_bi_vec[1], t_bi_vec[2];
        m_node_config.r_bi << r_bi_vec[0], r_bi_vec[1], r_bi_vec[2],
                              r_bi_vec[3], r_bi_vec[4], r_bi_vec[5],
                              r_bi_vec[6], r_bi_vec[7], r_bi_vec[8];

        m_builder_config.lidar_filter_num = config["lidar_filter_num"].as<int>();
        m_builder_config.lidar_min_range = config["lidar_min_range"].as<double>();
        m_builder_config.lidar_max_range = config["lidar_max_range"].as<double>();
        m_builder_config.scan_resolution = config["scan_resolution"].as<double>();
        m_builder_config.map_resolution = config["map_resolution"].as<double>();
        m_builder_config.cube_len = config["cube_len"].as<double>();
        m_builder_config.det_range = config["det_range"].as<double>();
        m_builder_config.move_thresh = config["move_thresh"].as<double>();
        m_builder_config.na = config["na"].as<double>();
        m_builder_config.ng = config["ng"].as<double>();
        m_builder_config.nba = config["nba"].as<double>();
        m_builder_config.nbg = config["nbg"].as<double>();

        m_builder_config.imu_init_num = config["imu_init_num"].as<int>();
        m_builder_config.imu_init_duration = config["imu_init_duration"].as<double>();
        if(config["imu_init_max_gap"])
            m_builder_config.imu_init_max_gap=config["imu_init_max_gap"].as<double>();
        m_builder_config.imu_init_max_gyro = config["imu_init_max_gyro"].as<double>();
        m_builder_config.imu_init_max_gyro_std = config["imu_init_max_gyro_std"].as<double>();
        m_builder_config.imu_init_max_acc_std = config["imu_init_max_acc_std"].as<double>();
        m_builder_config.near_search_num = config["near_search_num"].as<int>();
        m_builder_config.ieskf_max_iter = config["ieskf_max_iter"].as<int>();
        m_builder_config.gravity_align = config["gravity_align"].as<bool>();
        m_builder_config.esti_il = config["esti_il"].as<bool>();
        std::vector<double> t_il_vec = config["t_il"].as<std::vector<double>>();
        std::vector<double> r_il_vec = config["r_il"].as<std::vector<double>>();
        m_builder_config.t_il << t_il_vec[0], t_il_vec[1], t_il_vec[2];
        m_builder_config.r_il << r_il_vec[0], r_il_vec[1], r_il_vec[2], r_il_vec[3], r_il_vec[4], r_il_vec[5], r_il_vec[6], r_il_vec[7], r_il_vec[8];
        m_builder_config.lidar_cov_inv = config["lidar_cov_inv"].as<double>();
    }

    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        const double wall_stamp = Utils::getSec(msg->header);
        std::lock_guard<std::mutex> lock(m_state_data.sensor_mutex);
        const auto &clock = m_state_data.sensor_clock;
        const double now = observeSensorClock();
        double timestamp = clock.toSensor(wall_stamp);
        if (m_node_config.host_wall_timestamps &&
            !clock.currentEpoch(timestamp, timestamp, clock.toSensor(now))) {
            return;
        }
        // Keep native acceleration units; IMUProcessor normalizes them once.
        const IMUData sample(V3D(msg->linear_acceleration.x,msg->linear_acceleration.y,msg->linear_acceleration.z),
                             V3D(msg->angular_velocity.x,msg->angular_velocity.y,msg->angular_velocity.z), timestamp);
        m_state_data.sensors.pushImu(sample);
    }

    void lidarCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        Vec<uint8_t> tags;
        auto cloud = Utils::livox2PCL(*msg, m_builder_config.lidar_filter_num,
            m_builder_config.lidar_min_range, m_builder_config.lidar_max_range, tags);
        std::lock_guard<std::mutex> lock(m_state_data.sensor_mutex);
        const auto &clock = m_state_data.sensor_clock;
        const double now = observeSensorClock();
        const double start = clock.toSensor(Utils::getSec(msg->header));
        const double end = cloud->empty() ? start : start+cloud->points.back().curvature/1000.;
        if (m_node_config.host_wall_timestamps &&
            !clock.currentEpoch(start, end, clock.toSensor(now))) {
            return;
        }
        m_state_data.sensors.pushScan(cloud,start,end,std::move(tags));
    }

    // All observations run under sensor_mutex so both streams share one offset.
    double observeSensorClock()
    {
        const double now = get_clock()->now().seconds();
        if (m_node_config.host_wall_timestamps) {
            const double steady = std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const double step = m_state_data.sensor_clock.observe(now, steady);
            if (step != 0.0) {
                RCLCPP_WARN(get_logger(), "Host clock step %.3f s; keeping LiDAR and IMU integration time continuous",
                    step);
            }
        }
        return now;
    }

    bool syncPackage()
    {
        std::lock_guard<std::mutex> lock(m_state_data.sensor_mutex);
        if (m_state_data.sensors.reset_required) {
            m_reset_requested = true;
            m_state_data.sensors.reset_required = false;
        }
        const double wall_now = observeSensorClock();
        return m_state_data.sensors.take(m_package,m_state_data.sensor_clock.toSensor(wall_now));
    }

    void publishCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub,
                      CloudType::Ptr cloud, const std::string &frame_id, double time,
                      const Vec<uint8_t> *tags = nullptr)
    {
        if (pub->get_subscription_count() <= 0)
            return;
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud, cloud_msg);
        if (tags && tags->size() == cloud->size() && cloud_msg.height == 1 &&
            cloud_msg.row_step == cloud_msg.width * cloud_msg.point_step) {
            const auto original_step = cloud_msg.point_step;
            sensor_msgs::msg::PointField tag_field;
            tag_field.name = "livox_tag";
            tag_field.offset = original_step;
            tag_field.datatype = sensor_msgs::msg::PointField::UINT8;
            tag_field.count = 1;
            cloud_msg.fields.push_back(tag_field);
            // Keep the existing floating-point fields aligned in every point.
            cloud_msg.point_step += sizeof(float);
            cloud_msg.row_step = cloud_msg.width * cloud_msg.point_step;
            auto original_data = std::move(cloud_msg.data);
            cloud_msg.data.resize(cloud_msg.row_step);
            for (size_t i = 0; i < tags->size(); ++i) {
                auto *point = cloud_msg.data.data() + i * cloud_msg.point_step;
                std::memcpy(point, original_data.data() + i * original_step, original_step);
                point[original_step] = (*tags)[i];
            }
        }
        cloud_msg.header.frame_id = frame_id;
        cloud_msg.header.stamp = Utils::getTime(time);
        pub->publish(cloud_msg);
    }

    void publishOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id, std::string child_frame, const double &time)
    {
        if (odom_pub->get_subscription_count() <= 0)
            return;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.header.stamp = Utils::getTime(time);
        odom.child_frame_id = child_frame;
        M3D r_wb;
        V3D t_wb;
        getPlanarBasePose(r_wb, t_wb);
        odom.pose.pose.position.x = t_wb.x();
        odom.pose.pose.position.y = t_wb.y();
        odom.pose.pose.position.z = t_wb.z();
        Eigen::Quaterniond q(r_wb);
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        // The filter velocity is the IMU-origin velocity in the world frame.
        // Express only its planar part in the flattened navigation base frame.
        V3D vel = r_wb.transpose() * m_kf->x().v;
        odom.twist.twist.linear.x = vel.x();
        odom.twist.twist.linear.y = vel.y();
        odom.twist.twist.linear.z = 0.0;
        odom_pub->publish(odom);
    }

    void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub, std::string frame_id, const double &time)
    {
        if (path_pub->get_subscription_count() <= 0)
            return;
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = Utils::getTime(time);
        M3D r_wb;
        V3D t_wb;
        getPlanarBasePose(r_wb, t_wb);
        pose.pose.position.x = t_wb.x();
        pose.pose.position.y = t_wb.y();
        pose.pose.position.z = t_wb.z();
        Eigen::Quaterniond q(r_wb);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();
        m_state_data.path.poses.push_back(pose);
        if (m_state_data.path.poses.size()>2000)
            m_state_data.path.poses.erase(m_state_data.path.poses.begin());
        path_pub->publish(m_state_data.path);
    }

    static geometry_msgs::msg::TransformStamped makeTransform(
        const std::string &frame_id, const std::string &child_frame,
        const M3D &rotation, const V3D &translation, double time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = frame_id;
        transformStamped.child_frame_id = child_frame;
        transformStamped.header.stamp = Utils::getTime(time);
        const Eigen::Quaterniond q(rotation);
        transformStamped.transform.translation.x = translation.x();
        transformStamped.transform.translation.y = translation.y();
        transformStamped.transform.translation.z = translation.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        return transformStamped;
    }

    /**
     * Convert the filter state (world/odom -> IMU) to world/odom -> base_link.
     * T_w_i = T_w_b * T_b_i, therefore:
     *   R_w_b = R_w_i * R_b_i^T
     *   t_w_b = t_w_i - R_w_b * t_b_i
     */
    void getBasePose(const State &state, M3D &r_wb, V3D &t_wb) const
    {
        r_wb = state.r_wi * m_node_config.r_bi.transpose();
        t_wb = state.t_wi - r_wb * m_node_config.t_bi;
    }

    void getBasePose(M3D &r_wb, V3D &t_wb) const
    {
        getBasePose(m_kf->x(), r_wb, t_wb);
    }

    static void writeValues(std::ostream &out, std::initializer_list<double> values)
    {
        out << '[';
        const char *separator = "";
        for (double value : values) {
            out << separator;
            if (std::isfinite(value)) {
                out << value;
            } else {
                out << "null";
            }
            separator = ",";
        }
        out << ']';
    }

    void writePoseStage(std::ostream &out, const State &state) const
    {
        M3D rotation;
        V3D position;
        getBasePose(state, rotation, position);
        const Eigen::Quaterniond orientation(rotation);
        out << "{\"base_position_odom_m\":";
        writeValues(out, {position.x(), position.y(), position.z()});
        out << ",\"base_orientation_odom_xyzw\":";
        writeValues(out, {orientation.x(), orientation.y(), orientation.z(), orientation.w()});
        out << ",\"gyro_bias_imu_rad_s\":";
        writeValues(out, {state.bg.x(), state.bg.y(), state.bg.z()});
        out << ",\"accel_bias_imu_m_s2\":";
        writeValues(out, {state.ba.x(), state.ba.y(), state.ba.z()});
        out << ",\"gravity_odom_m_s2\":";
        writeValues(out, {state.g.x(), state.g.y(), state.g.z()});
        out << '}';
    }

    void publishTracking(std::ostringstream &detail)
    {
        detail << '}';
        std_msgs::msg::String tracking;
        tracking.data = detail.str();
        m_tracking_pub->publish(tracking);
    }

    /**
     * Project the full 6-DoF LIO base pose onto the horizontal navigation
     * plane. Nav2 and AMCL require a planar odom -> base_link transform; if
     * roll, pitch, or z leak into it, AMCL compensates them in map -> odom and
     * the local and global costmaps no longer remain coplanar.
     */
    void getPlanarBasePose(M3D &r_wb, V3D &t_wb) const
    {
        M3D r_wb_3d;
        getBasePose(r_wb_3d, t_wb);

        const double yaw = std::atan2(r_wb_3d(1, 0), r_wb_3d(0, 0));
        const double cos_yaw = std::cos(yaw);
        const double sin_yaw = std::sin(yaw);
        r_wb << cos_yaw, -sin_yaw, 0.0,
                 sin_yaw,  cos_yaw, 0.0,
                 0.0,      0.0,     1.0;
        t_wb.z() = 0.0;
    }

    void resetBuilder(std::optional<double> ground_height = std::nullopt)
    {
        std::optional<FlatGround> flat_ground;
        if (m_flat_ground_enabled) {
            flat_ground.emplace(m_node_config.r_bi, m_node_config.t_bi, ground_height);
        }
        m_kf = std::make_shared<IESKF>();
        m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf, std::move(flat_ground));
    }

    void timerCB()
    {
        if (!syncPackage())
            return;
        const double sensor_stamp = m_package.cloud_end_time;
        const double scan_gap = sensor_stamp - m_last_processed_stamp;
        const char *reset_reason = nullptr;
        if (m_reset_requested) {
            reset_reason = "invalid sensor history or tracking state";
        } else if (m_last_processed_stamp >= 0. && scan_gap <= 0.) {
            reset_reason = "scan time did not advance";
        } else if (m_last_processed_stamp >= 0. && scan_gap > m_max_sync_gap) {
            // Coalescing stale LiDAR scans can leave a longer interval even
            // though the IMU history needed for propagation is intact.
            const bool can_bridge = m_builder->status() == BuilderStatus::MAPPING &&
                m_have_previous_pose &&
                imuCoversScanGap(m_package, m_last_processed_stamp,
                                 m_max_imu_bridge_time, m_builder_config.imu_init_max_gap);
            if (can_bridge) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Bridging %.3f s LiDAR update gap with continuous IMU", scan_gap);
            } else {
                reset_reason = "scan gap with insufficient IMU coverage";
            }
        }
        if (reset_reason) {
            m_last_good_stamp.store(-1.);
            m_anchor_after_init=m_have_trusted_pose;
            if (m_anchor_after_init) {
                m_anchor_position=m_previous_position;
                m_anchor_yaw=std::atan2(m_previous_rotation(1,0),m_previous_rotation(0,0));
            }
            const auto ground_height = m_anchor_after_init ? m_builder->groundHeight() : std::nullopt;
            resetBuilder(ground_height);
            m_have_height_reference = m_have_height_reference && m_anchor_after_init;
            m_have_previous_pose = false;
            m_state_data.path.poses.clear();
            m_reset_requested = false;
            RCLCPP_WARN(get_logger(),
                "Sensor discontinuity: restarting stationary IMU initialization (%s, scan gap %.3f s)",
                reset_reason, scan_gap);
        }
        m_last_processed_stamp = sensor_stamp;
        auto t1 = std::chrono::steady_clock::now();
        const BuilderStatus previous_phase = m_builder->status();
        const State before_imu = m_kf->x();
        State after_imu_prediction;
        m_builder->process(m_package, &after_imu_prediction);
        if (m_builder->status()==BuilderStatus::MAP_INIT && m_anchor_after_init) {
            anchorInitializedPose(m_kf->x().r_wi,m_kf->x().t_wi,m_node_config.r_bi,
                m_node_config.t_bi,m_anchor_position,m_anchor_yaw);
            m_anchor_after_init=false;
        }
        auto t2 = std::chrono::steady_clock::now();

        double wall_now, stamp, scan_start_stamp;
        size_t queue_depth, dropped;
        {
            std::lock_guard<std::mutex> lock(m_state_data.sensor_mutex);
            wall_now = observeSensorClock();
            stamp = m_state_data.sensor_clock.toWall(sensor_stamp);
            scan_start_stamp = m_state_data.sensor_clock.toWall(m_package.cloud_start_time);
            queue_depth = m_state_data.sensors.scans.size();
            dropped = m_state_data.sensors.dropped_scans;
        }

        if (m_node_config.print_time_cost)
        {
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
            RCLCPP_WARN(this->get_logger(), "Time cost: %.2f ms", time_used);
        }

        if (m_builder->status() != BuilderStatus::MAPPING) {
            m_last_good_stamp.store(-1.);
            if (previous_phase == BuilderStatus::IMU_INIT && m_builder->status() == BuilderStatus::MAP_INIT) {
                std::ostringstream detail;
                detail << std::setprecision(16) << "{\"stamp\":" << stamp
                       << ",\"scan_start_stamp\":" << scan_start_stamp
                       << ",\"phase\":\"imu_initialized\",\"measurement_updated\":false,\"healthy\":false"
                       << ",\"pose_stages\":{\"after_imu_initialization\":";
                writePoseStage(detail, m_kf->x());
                detail << '}';
                publishTracking(detail);
            } else if (m_flat_ground_enabled && previous_phase == BuilderStatus::MAP_INIT) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Waiting for supported horizontal floor before initializing the local map");
            }
            return;
        }

        M3D r_full,r_planar,r_cloud;V3D t_full,t_planar,t_cloud;
        getBasePose(r_full,t_full);getPlanarBasePose(r_planar,t_planar);
        if(!m_have_height_reference){m_initial_base_z=t_full.z();m_have_height_reference=true;}
        planarCloudTransform(r_full,t_full,r_planar,t_planar,m_initial_base_z,r_cloud,t_cloud);

        const double output_age = wall_now - stamp;
        // After a backward wall step, let ROS time pass the last TF stamp.
        // The estimator keeps tracking while consumers wait for fresh TF.
        const bool fresh_output = output_age >= -.05 && output_age <= m_max_output_age &&
            (!m_node_config.host_wall_timestamps || stamp > m_last_published_wall_stamp);
        const bool plausible = r_full.allFinite() && t_full.allFinite() && m_kf->x().v.allFinite() &&
            m_kf->x().v.norm() <= m_max_tracking_speed &&
            (!m_have_previous_pose || (sensor_stamp>m_previous_stamp &&
             (t_full-m_previous_position).norm() <= m_max_tracking_speed*(sensor_stamp-m_previous_stamp)));
        const auto processor = m_builder->lidar_processor();
        const bool trusted = plausible && processor->measurement_updated();
        if (trusted && fresh_output)
            m_last_good_stamp.store(stamp);
        else m_last_good_stamp.store(-1.);
        if (!plausible) {
            m_reset_requested = true;
            RCLCPP_ERROR(get_logger(),"Implausible LIO state; suppressing TF and restarting initialization");
        }
        if (trusted) {
            m_previous_position=t_full; m_previous_rotation=r_full; m_previous_stamp=sensor_stamp; m_have_previous_pose=true; m_have_trusted_pose=true;
        }
        std::ostringstream detail;
        detail<<std::setprecision(16)<<"{\"stamp\":"<<stamp
              <<",\"effective_points\":"<<processor->effective_points()
              <<",\"translation_eigen_ratio\":"<<processor->translation_condition_ratio()
              <<",\"weak_translation\":"<<(processor->translation_condition_ratio()<.01?"true":"false")
              <<",\"measurement_updated\":"<<(processor->measurement_updated()?"true":"false")
              <<",\"healthy\":"<<(trusted && fresh_output?"true":"false")
              <<",\"queue_depth\":"<<queue_depth<<",\"dropped_scans\":"<<dropped
              <<",\"processing_ms\":"<<std::chrono::duration<double,std::milli>(t2-t1).count()
              <<",\"output_age\":"<<output_age
              <<",\"scan_start_stamp\":"<<scan_start_stamp
              <<",\"phase\":\""<<(previous_phase == BuilderStatus::MAP_INIT ? "map_initialized" : "tracking")<<"\""
              <<",\"initial_base_z_m\":"<<m_initial_base_z;
        if (const auto height = m_builder->groundHeight()) {
            detail << ",\"ground_reference_odom_z_m\":" << *height - m_initial_base_z
                   << ",\"ground_constraint_points\":" << processor->ground_points();
        }
        detail << ",\"pose_stages\":{\"before_imu_prediction\":";
        writePoseStage(detail, before_imu);
        detail << ",\"after_imu_prediction\":";
        writePoseStage(detail, after_imu_prediction);
        if (previous_phase == BuilderStatus::MAPPING) {
            detail << ",\"after_lidar_update\":";
            writePoseStage(detail, m_kf->x());
        } else if (m_flat_ground_enabled) {
            detail << ",\"after_ground_initialization\":";
            writePoseStage(detail, m_kf->x());
        }
        detail << '}';
        publishTracking(detail);
        if (!plausible || !fresh_output) {return;}
        m_last_published_wall_stamp = stamp;
        m_tf_broadcaster->sendTransform(makeTransform(
            m_node_config.world_frame, m_node_config.body_frame, r_planar, t_planar, stamp));
        publishOdometry(m_odom_pub,m_node_config.world_frame,m_node_config.body_frame,stamp);

        // Lidar -> IMU (internal Mid-360 extrinsic), then IMU -> base_link
        // (vehicle installation extrinsic). The published frame now matches
        // the actual point coordinates.
        CloudType::Ptr imu_cloud = m_builder->lidar_processor()->transformCloud(
            m_package.cloud, m_kf->x().r_il, m_kf->x().t_il);
        CloudType::Ptr body_cloud = m_builder->lidar_processor()->transformCloud(
            imu_cloud, m_node_config.r_bi, m_node_config.t_bi);
        if (m_navigation_cloud_pub->get_subscription_count() > 0)
        {
            // Obstacle heights are relative to the CURRENT physical base. Keep
            // roll/pitch leveling, but do not add the LIO heave relative to its
            // initial height: that can lift a flat floor into the obstacle band.
            const CloudType::Ptr navigation_cloud = m_builder->lidar_processor()->transformCloud(
                body_cloud, r_cloud, V3D::Zero());
            publishCloud(m_navigation_cloud_pub, navigation_cloud,
                         m_node_config.body_cloud_frame, stamp);
        }
        body_cloud=m_builder->lidar_processor()->transformCloud(body_cloud,r_cloud,t_cloud);

        // The transform exactly matches the chassis -> body_cloud conversion.
        // Consumers can pair it with a scan without changing the navigation TF.
        m_cloud_chassis_pub->publish(makeTransform(
            m_node_config.body_cloud_frame, "fastlio_chassis", r_cloud, t_cloud, stamp));
        if (const auto height = m_builder->groundHeight()) {
            geometry_msgs::msg::PointStamped reference;
            reference.header.frame_id = m_node_config.world_frame;
            reference.header.stamp = Utils::getTime(stamp);
            reference.point.z = *height - m_initial_base_z;
            m_ground_reference_pub->publish(reference);
        }
        publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_cloud_frame, stamp, &m_package.lidar_tags);

        CloudType::Ptr world_cloud = m_builder->lidar_processor()->transformCloud(body_cloud,r_planar,t_planar);

        publishCloud(m_world_cloud_pub, world_cloud, m_node_config.world_frame, stamp);

        publishPath(m_path_pub, m_node_config.world_frame, stamp);

    }

private:
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr m_lidar_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr m_cloud_chassis_pub;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr m_ground_reference_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_navigation_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_tracking_pub;
    bool m_have_height_reference=false;
    bool m_flat_ground_enabled=false;
    double m_initial_base_z=0.;

    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::CallbackGroup::SharedPtr m_imu_cb_group, m_lidar_cb_group, m_health_group;
    rclcpp::TimerBase::SharedPtr m_health_timer;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr m_health_pub;
    std::atomic<double> m_last_good_stamp{-1.};
    double m_max_output_age=.30, m_max_sync_gap=.5, m_max_imu_bridge_time=1., m_max_tracking_speed=3.;
    double m_last_processed_stamp=-1., m_previous_stamp=0.;
    double m_last_published_wall_stamp=-1.;
    V3D m_previous_position=V3D::Zero(), m_anchor_position=V3D::Zero();
    M3D m_previous_rotation=M3D::Identity();
    double m_anchor_yaw=0.;
    bool m_anchor_after_init=false;
    bool m_reset_requested=false, m_have_previous_pose=false, m_have_trusted_pose=false;
    rclcpp::CallbackGroup::SharedPtr m_processing_cb_group;
    StateData m_state_data;
    SyncPackage m_package;
    NodeConfig m_node_config;
    Config m_builder_config;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<MapBuilder> m_builder;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LIONode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
