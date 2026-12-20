#include "flat_ground.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace
{
constexpr double radius = 4.0;
constexpr double inner_radius = .5;
constexpr double cell_size = .15;
constexpr double floor_distance = .025;
constexpr double max_offset = .08;
constexpr double max_slope = .14;
constexpr int minimum_points = 30;
constexpr int grid_size = static_cast<int>(2 * radius / cell_size) + 1;

bool inFootprintRange(const V3D &point)
{
    const double distance_squared = point.head<2>().squaredNorm();
    return distance_squared >= inner_radius * inner_radius && distance_squared < radius * radius;
}

bool plausiblePlane(const V3D &plane)
{
    return plane.allFinite() && plane.head<2>().norm() <= max_slope && std::abs(plane.z()) <= max_offset;
}

std::optional<V3D> fitGround(const CloudType &cloud, const M3D &rotation, const V3D &translation)
{
    std::vector<V3D> cells(grid_size * grid_size);
    std::vector<bool> occupied(cells.size(), false);
    for (const auto &point : cloud) {
        const V3D p = rotation * point.getVector3fMap().cast<double>() + translation;
        if (!p.allFinite() || !inFootprintRange(p) || std::abs(p.z()) > .30) {
            continue;
        }
        const int x = static_cast<int>((p.x() + radius) / cell_size);
        const int y = static_cast<int>((p.y() + radius) / cell_size);
        const auto index = x * grid_size + y;
        if (!occupied[index] || p.z() < cells[index].z()) {
            cells[index] = p;
            occupied[index] = true;
        }
    }
    std::vector<V3D> points;
    for (size_t i = 0; i < cells.size(); ++i) {
        if (occupied[i]) {
            points.push_back(cells[i]);
        }
    }
    const int required = std::max(minimum_points, static_cast<int>(std::ceil(.35 * points.size())));
    if (points.size() < static_cast<size_t>(required)) {
        return std::nullopt;
    }

    std::mt19937 random(0);
    std::uniform_int_distribution<size_t> sample(0, points.size() - 1);
    V3D best = V3D::Zero();
    int best_count = 0;
    for (int attempt = 0; attempt < 80; ++attempt) {
        const V3D &p = points[sample(random)];
        const V3D normal = (points[sample(random)] - p).cross(points[sample(random)] - p);
        if (std::abs(normal.z()) < 1e-5) {
            continue;
        }
        const V3D plane(-normal.x() / normal.z(), -normal.y() / normal.z(), normal.dot(p) / normal.z());
        if (!plausiblePlane(plane)) {
            continue;
        }
        const int count = std::count_if(points.begin(), points.end(), [&](const V3D &q) {
            return std::abs(q.z() - plane.head<2>().dot(q.head<2>()) - plane.z()) <= floor_distance;
        });
        if (count > best_count) {
            best = plane;
            best_count = count;
        }
    }
    if (best_count < required) {
        return std::nullopt;
    }

    for (int iteration = 0; iteration < 2; ++iteration) {
        M3D gram = M3D::Zero();
        V3D rhs = V3D::Zero();
        int count = 0;
        for (const auto &p : points) {
            const V3D row(p.x(), p.y(), 1.0);
            if (std::abs(p.z() - row.dot(best)) <= floor_distance) {
                gram += row * row.transpose();
                rhs += row * p.z();
                ++count;
            }
        }
        if (count < required) {
            return std::nullopt;
        }
        const V2D mean = gram.block<2, 1>(0, 2) / count;
        const M2D covariance = gram.topLeftCorner<2, 2>() / count - mean * mean.transpose();
        const Eigen::SelfAdjointEigenSolver<M2D> eigen(covariance, Eigen::EigenvaluesOnly);
        if (eigen.info() != Eigen::Success || eigen.eigenvalues().minCoeff() < .02) {
            return std::nullopt;
        }
        best = gram.ldlt().solve(rhs);
        if (!plausiblePlane(best)) {
            return std::nullopt;
        }
    }
    return best;
}
}

bool GroundObservation::contains(const V3D &point) const
{
    return std::abs(normal_lidar.dot(point) + offset_lidar) <= floor_distance &&
           inFootprintRange(lidar_to_leveled * point + lidar_origin_from_chassis);
}

FlatGround::FlatGround(const M3D &imu_to_base, const V3D &imu_origin_in_base,
                       std::optional<double> height)
    : imu_to_base_(imu_to_base),
      base_to_imu_lever_(imu_to_base.transpose() * imu_origin_in_base),
      height_(height)
{
}

std::optional<GroundObservation> FlatGround::observe(const CloudType &cloud, const State &state) const
{
    const M3D rotation = state.r_wi * state.r_il;
    const V3D origin = state.r_wi * (state.t_il + base_to_imu_lever_);
    const auto plane = fitGround(cloud, rotation, origin);
    if (!plane) {
        return std::nullopt;
    }
    const V3D normal(-plane->x(), -plane->y(), 1.);
    const double offset = (normal.dot(origin) - plane->z()) / normal.norm();
    const V3D normal_lidar = rotation.transpose() * normal.normalized();
    const double observed_height = (state.t_wi + state.r_wi * state.t_il
        - rotation * (offset * normal_lidar)).z();
    if (height_ && std::abs(observed_height - *height_) > .15) {
        return std::nullopt;
    }
    return GroundObservation{normal_lidar, offset, rotation, origin, height_.value_or(observed_height)};
}

void FlatGround::initialize(State &state, const GroundObservation &ground)
{
    const V3D base = state.t_wi - state.r_wi * base_to_imu_lever_;
    const M3D body = state.r_wi * imu_to_base_.transpose();
    const V3D normal_world = state.r_wi * state.r_il * ground.normal_lidar;
    M3D correction = Eigen::Quaterniond::FromTwoVectors(normal_world, V3D::UnitZ()).toRotationMatrix();
    const M3D leveled = correction * body;
    const double yaw_delta = std::atan2(body(1, 0), body(0, 0)) -
                             std::atan2(leveled(1, 0), leveled(0, 0));
    correction = Eigen::AngleAxisd(yaw_delta, V3D::UnitZ()).toRotationMatrix() * correction;
    state.r_wi = correction * state.r_wi;
    state.v = correction * state.v;
    state.t_wi = base + state.r_wi * base_to_imu_lever_;
    const V3D floor_lidar = -ground.offset_lidar * ground.normal_lidar;
    const double observed = (state.t_wi + state.r_wi * (state.r_il * floor_lidar + state.t_il)).z();
    if (height_) {
        state.t_wi.z() += *height_ - observed;
    } else {
        height_ = observed;
    }
}

void FlatGround::constrainVelocity(const State &state, const V3D &measured_gyro, M21D &H, V21D &b) const
{
    // Compensate for vertical motion of the side-mounted IMU as the chassis rotates.
    const V3D lever_velocity = (measured_gyro - state.bg).cross(base_to_imu_lever_);
    const double residual = state.v.z() - (state.r_wi * lever_velocity).z();
    Eigen::Matrix<double, 1, 21> J = Eigen::Matrix<double, 1, 21>::Zero();
    J.segment<3>(0) = state.r_wi.row(2) * Sophus::SO3d::hat(lever_velocity);
    J(14) = 1.;
    J.segment<3>(15) = -state.r_wi.row(2) * Sophus::SO3d::hat(base_to_imu_lever_);
    constexpr double information = 1. / (.04 * .04);
    H += information * J.transpose() * J;
    b += information * J.transpose() * residual;
}
