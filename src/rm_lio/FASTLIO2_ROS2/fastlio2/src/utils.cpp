#include "utils.h"
#include <algorithm>

pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::livox2PCL(
    const livox_ros_driver2::msg::CustomMsg &msg, int filter_num,
    double min_range, double max_range, std::vector<uint8_t> &tags)
{
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZINormal>>();
    const size_t count = std::min<size_t>(msg.point_num, msg.points.size());
    std::vector<size_t> retained;
    retained.reserve(count / filter_num + 1);
    for (size_t i = 0; i < count; i += filter_num) {
        const auto &point = msg.points[i];
        const float squared_range = point.x * point.x + point.y * point.y + point.z * point.z;
        if (point.line < 4 && (point.tag & 0x30) <= 0x10 &&
            squared_range >= min_range * min_range && squared_range <= max_range * max_range) {
            retained.push_back(i);
        }
    }
    // The deskewer expects acquisition order. Sort indices so the retained
    // points and their original measurement tags are copied in the same order.
    std::sort(retained.begin(), retained.end(), [&](size_t a, size_t b) {
        return msg.points[a].offset_time < msg.points[b].offset_time;
    });
    cloud->reserve(retained.size());
    tags.clear();
    tags.reserve(retained.size());
    for (size_t index : retained) {
        const auto &point = msg.points[index];
        pcl::PointXYZINormal p;
        p.x = point.x;
        p.y = point.y;
        p.z = point.z;
        p.intensity = point.reflectivity;
        p.curvature = point.offset_time / 1000000.0f;
        cloud->push_back(p);
        tags.push_back(point.tag);
    }
    return cloud;
}

double Utils::getSec(std_msgs::msg::Header &header)
{
    return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}
builtin_interfaces::msg::Time Utils::getTime(const double &sec)
{
    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = static_cast<int32_t>(sec);
    time_msg.nanosec = static_cast<uint32_t>((sec - time_msg.sec) * 1e9);
    return time_msg;
}
