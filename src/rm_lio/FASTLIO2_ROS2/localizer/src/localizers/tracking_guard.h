#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <optional>

struct TrackingCorrection
{
    bool accepted = false;
    double translation = std::numeric_limits<double>::infinity();
    double rotation = std::numeric_limits<double>::infinity();
};

// Compare to the odometry prediction for THIS scan, not the preceding scan.
// Initial/manual relocalization can deliberately establish a distant pose.
inline TrackingCorrection checkTrackingCorrection(
    const Eigen::Matrix4f &prediction, const Eigen::Matrix4f &candidate,
    double max_translation, double max_rotation, bool relocalizing)
{
    TrackingCorrection result;
    if (!prediction.allFinite() || !candidate.allFinite())
        return result;
    result.translation = (candidate.block<3, 1>(0, 3) -
                          prediction.block<3, 1>(0, 3)).norm();
    const Eigen::Matrix3f relative_rotation =
        prediction.block<3, 3>(0, 0).transpose() * candidate.block<3, 3>(0, 0);
    result.rotation = std::abs(Eigen::AngleAxisf(relative_rotation).angle());
    result.accepted = std::isfinite(result.rotation) &&
        (relocalizing || (result.translation <= max_translation &&
                         result.rotation <= max_rotation));
    return result;
}

class StationaryReacquisition
{
public:
    void reset() { offset_.reset(); confirmations_ = 0; }

    std::optional<Eigen::Matrix4f> guess(double stamp, const Eigen::Matrix4f &odom_body)
    {
        if (stamp < last_stamp_ || stamp - last_stamp_ > 1.5) {
            reset();
        }
        if (offset_) {
            return (*offset_ * odom_body).eval();
        }
        return std::nullopt;
    }

    bool confirm(double stamp, const Eigen::Matrix4f &prediction,
                 const Eigen::Matrix4f &odom_body, const Eigen::Matrix4f &candidate,
                 double inliers, double fitness, std::size_t points)
    {
        if (points < 1000 || !std::isfinite(inliers) || inliers < .90 ||
            !std::isfinite(fitness) || fitness < 0. || fitness > .02 ||
            !checkTrackingCorrection(prediction, candidate, 2.25, .2618, false).accepted) {
            reset();
            return false;
        }
        const auto previous = guess(stamp, odom_body);
        if (previous && stamp - last_stamp_ < .25) {
            return false;
        }
        const bool agrees = previous &&
            checkTrackingCorrection(*previous, candidate, .15, .0873, false).accepted;
        confirmations_ = agrees ? confirmations_ + 1 : 1;
        offset_ = candidate * odom_body.inverse();
        last_stamp_ = stamp;
        return confirmations_ >= 3;
    }

    int confirmations() const { return confirmations_; }

private:
    std::optional<Eigen::Matrix4f> offset_;
    double last_stamp_ = -1.;
    int confirmations_ = 0;
};
