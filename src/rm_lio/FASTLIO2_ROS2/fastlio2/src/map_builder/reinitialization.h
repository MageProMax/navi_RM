#pragma once
#include "commons.h"
#include <cmath>

// Re-estimate gravity after a sensor outage, while keeping odom's origin and
// the last trusted base pose. Apply before constructing the new local map.
inline void anchorInitializedPose(M3D & imu_rotation,V3D & imu_position,
    const M3D & base_imu_rotation,const V3D & base_imu_position,
    const V3D & base_position,double base_yaw)
{
    const M3D base_rotation=imu_rotation*base_imu_rotation.transpose();
    const double yaw=std::atan2(base_rotation(1,0),base_rotation(0,0));
    imu_rotation=Eigen::AngleAxisd(base_yaw-yaw,V3D::UnitZ()).toRotationMatrix()*imu_rotation;
    imu_position=base_position+imu_rotation*base_imu_rotation.transpose()*base_imu_position;
}
