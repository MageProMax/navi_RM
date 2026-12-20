#pragma once
#include "imu_processor.h"
#include "lidar_processor.h"

enum BuilderStatus
{
    IMU_INIT,
    MAP_INIT,
    MAPPING
};

class MapBuilder
{
public:
    MapBuilder(Config &config, std::shared_ptr<IESKF> kf,
               std::optional<FlatGround> flat_ground = std::nullopt);

    void process(SyncPackage &package, State *imu_prediction = nullptr);
    BuilderStatus status() { return m_status; }    
    std::shared_ptr<LidarProcessor> lidar_processor(){return m_lidar_processor;}
    std::optional<double> groundHeight() const
    {
        return m_flat_ground ? m_flat_ground->height() : std::nullopt;
    }

private:
    Config m_config;
    BuilderStatus m_status;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<IMUProcessor> m_imu_processor;
    std::shared_ptr<LidarProcessor> m_lidar_processor;
    std::optional<FlatGround> m_flat_ground;
};
