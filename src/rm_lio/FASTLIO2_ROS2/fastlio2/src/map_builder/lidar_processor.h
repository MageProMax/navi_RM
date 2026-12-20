#pragma once
#include "commons.h"
#include "ieskf.h"
#include "flat_ground.h"
#include "ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>

struct LocalMap
{
    bool initialed = false;
    BoxPointType local_map_corner;
    Vec<BoxPointType> cub_to_rm;
};

class LidarProcessor
{
public:
    LidarProcessor(Config &config, std::shared_ptr<IESKF> kf);

    void trimCloudMap();

    void incrCloudMap();

    void initCloudMap(PointVec &point_vec);

    void process(SyncPackage &package, const FlatGround *flat_ground = nullptr,
                 std::optional<GroundObservation> ground = std::nullopt);

    void updateLossFunc(State &state, SharedState &share_data);

    static CloudType::Ptr transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t);
    M3D r_wl() { return m_kf->x().r_wi * m_kf->x().r_il; }
    V3D t_wl() { return m_kf->x().t_wi + m_kf->x().r_wi * m_kf->x().t_il; }
    int effective_points() const { return m_effective_points; }
    double translation_condition_ratio() const { return m_translation_ratio; }
    bool measurement_updated() const { return m_measurement_updated; }
    int ground_points() const { return m_ground_points; }

private:
    Config m_config;
    LocalMap m_local_map;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<KD_TREE<PointType>> m_ikdtree;
    CloudType::Ptr m_cloud_lidar;
    CloudType::Ptr m_cloud_down_lidar;
    CloudType::Ptr m_cloud_down_world;
    // vector<bool> packs adjacent entries into a word; parallel writers race.
    std::vector<uint8_t> m_point_selected_flag;
    std::vector<uint8_t> m_fixed_floor_point;
    int m_effective_points=0;
    double m_translation_ratio=0.;
    bool m_measurement_updated=false;
    std::optional<GroundObservation> m_ground;
    int m_ground_points = 0;
    CloudType::Ptr m_norm_vec;
    CloudType::Ptr m_effect_cloud_lidar;
    CloudType::Ptr m_effect_norm_vec;
    std::vector<PointVec> m_nearest_points;
    struct PlaneMatch {
        V3D query;
        V4D plane;
        bool valid = false;
    };
    std::vector<PlaneMatch> m_plane_matches;
    pcl::VoxelGrid<PointType> m_scan_filter;
};
