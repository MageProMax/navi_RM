#pragma once

#include <optional>
#include "ieskf.h"

struct GroundObservation
{
    V3D normal_lidar;
    double offset_lidar;
    M3D lidar_to_leveled;
    V3D lidar_origin_from_chassis;
    double world_height;

    bool contains(const V3D &point) const;
};

// A horizontal floor datum for a known level site, based on observed returns.
class FlatGround
{
public:
    FlatGround(const M3D &imu_to_base, const V3D &imu_origin_in_base,
               std::optional<double> height);

    std::optional<GroundObservation> observe(const CloudType &cloud, const State &state) const;
    void initialize(State &state, const GroundObservation &ground);
    void constrainVelocity(const State &state, const V3D &measured_gyro, M21D &H, V21D &b) const;
    std::optional<double> height() const { return height_; }

private:
    M3D imu_to_base_;
    V3D base_to_imu_lever_;
    std::optional<double> height_;
};
