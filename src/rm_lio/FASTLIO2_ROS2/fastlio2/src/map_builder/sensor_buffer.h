#pragma once

#include "commons.h"
#include <cmath>
#include <deque>
#include <stdexcept>

inline bool imuCoversScanGap(const SyncPackage &package, double previous_scan_end,
                             double max_interval, double max_sample_gap)
{
    const double interval = package.cloud_end_time - previous_scan_end;
    if (interval <= 0.0 || interval > max_interval)
        return false;

    double last = previous_scan_end;
    for (const auto &sample : package.imus) {
        if (sample.time < previous_scan_end)
            continue;
        if (sample.time < last || sample.time - last > max_sample_gap)
            return false;
        last = sample.time;
    }
    return last > previous_scan_end && last <= package.cloud_end_time &&
           package.cloud_end_time - last <= max_sample_gap;
}

// Called under the node's sensor mutex. Skipping a LiDAR scan must never skip
// its IMU interval: propagation still starts at the last processed scan end.
class SensorBuffer
{
public:
    struct Scan { CloudType::Ptr cloud; double start; double end; Vec<uint8_t> tags; };
    std::deque<IMUData> imus;
    std::deque<Scan> scans;
    size_t max_scans = 3;
    double max_scan_age = .25;
    double imu_history = 10.;
    size_t dropped_scans = 0;
    bool reset_required = false;
    double last_imu = -1.;
    double last_scan = -1.;

    void pushImu(const IMUData & sample)
    {
        if (!std::isfinite(sample.time) || !sample.acc.allFinite() || !sample.gyro.allFinite()) {
            reset_required = true;
            return;
        }
        if (sample.time < last_imu) {
            imus.clear(); scans.clear(); last_scan = -1.; reset_required = true;
        }
        if (last_imu >= 0. && sample.time-last_imu > .05) {reset_required=true;}
        if (sample.time == last_imu) {return;}
        imus.push_back(sample);
        last_imu = sample.time;
        while (!imus.empty() && sample.time-imus.front().time > imu_history) {
            imus.pop_front(); reset_required = true;
        }
    }

    void pushScan(CloudType::Ptr cloud, double start, double end, Vec<uint8_t> tags = {})
    {
        if (!cloud || cloud->empty() || !std::isfinite(start) ||
            !std::isfinite(end) || end < start || end-start > .5) {
            ++dropped_scans;
            return;
        }
        if (start < last_scan) {
            scans.clear(); imus.clear(); last_imu = -1.; reset_required = true;
        }
        if (start == last_scan) {++dropped_scans; return;}
        last_scan = start;
        scans.push_back({std::move(cloud),start,end,std::move(tags)});
        while (scans.size() > max_scans) {scans.pop_front(); ++dropped_scans;}
    }

    bool take(SyncPackage & package, double now)
    {
        // Pick the newest scan fully covered by received IMU, without waiting
        // on a newer scan whose final IMU sample has not arrived yet.
        if (imus.empty() || scans.empty()) {return false;}
        size_t ready = scans.size();
        for (size_t i=0; i<scans.size(); ++i) {
            if (scans[i].end <= last_imu && scans[i].end <= now+.05) {ready=i;}
        }
        if (ready == scans.size()) {return false;}
        auto selected = std::move(scans[ready]);
        dropped_scans += ready;
        scans.erase(scans.begin(),scans.begin()+ready+1);
        if (now-selected.end > max_scan_age) {++dropped_scans; return false;}
        package.imus.clear();
        while (!imus.empty() && imus.front().time < selected.end) {
            package.imus.push_back(imus.front()); imus.pop_front();
        }
        if (package.imus.empty()) {++dropped_scans; return false;}
        package.cloud = selected.cloud;
        package.lidar_tags = std::move(selected.tags);
        package.cloud_start_time = selected.start;
        package.cloud_end_time = selected.end;
        return true;
    }
};
