#include "map_builder.h"
MapBuilder::MapBuilder(Config &config, std::shared_ptr<IESKF> kf,
                       std::optional<FlatGround> flat_ground)
    : m_config(config), m_kf(kf), m_flat_ground(std::move(flat_ground))
{
    if (config.ieskf_max_iter < 1)
        throw std::invalid_argument("ieskf_max_iter must be positive");
    m_kf->setMaxIter(static_cast<size_t>(config.ieskf_max_iter));
    m_imu_processor = std::make_shared<IMUProcessor>(config, kf);
    m_lidar_processor = std::make_shared<LidarProcessor>(config, kf);
    m_status = BuilderStatus::IMU_INIT;
}

void MapBuilder::process(SyncPackage &package, State *imu_prediction)
{
    if (m_status == BuilderStatus::IMU_INIT)
    {
        if (m_imu_processor->initialize(package))
            m_status = BuilderStatus::MAP_INIT;
        return;
    }

    m_imu_processor->undistort(package);
    if (imu_prediction) {
        *imu_prediction = m_kf->x();
    }
    const auto ground = m_flat_ground ? m_flat_ground->observe(*package.cloud, m_kf->x()) : std::nullopt;

    if (m_status == BuilderStatus::MAP_INIT)
    {
        if (m_flat_ground) {
            if (!ground) {
                return;
            }
            m_flat_ground->initialize(m_kf->x(), *ground);
        }
        CloudType::Ptr cloud_world = LidarProcessor::transformCloud(package.cloud, m_lidar_processor->r_wl(), m_lidar_processor->t_wl());
        m_lidar_processor->initCloudMap(cloud_world->points);
        m_status = BuilderStatus::MAPPING;
        return;
    }
    
    m_lidar_processor->process(package, m_flat_ground ? &*m_flat_ground : nullptr, ground);
}
