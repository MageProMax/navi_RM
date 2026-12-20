#include "map_builder/sensor_buffer.h"
#include "map_builder/sensor_clock.h"
#include "map_builder/imu_processor.h"
#include <iostream>
#include <stdexcept>

static void require(bool ok,const char * message) {if(!ok)throw std::runtime_error(message);}
static CloudType::Ptr cloud() {
    auto result=std::make_shared<CloudType>(); PointType point{};
    point.x=1.; result->push_back(point); return result;
}
static void imu(SensorBuffer & buffer,double begin,double end,const V3D & acc=V3D(0,0,1)) {
    for(int i=0;i<=static_cast<int>(std::round((end-begin)*200));++i) {
        double time=begin+i*.005; buffer.pushImu(IMUData(acc,V3D::Zero(),time));
    }
}
int main() {
    SensorBuffer buffer; imu(buffer,10.,10.8);
    for(int i=0;i<6;++i)buffer.pushScan(cloud(),10.+i*.1,10.1+i*.1,{static_cast<uint8_t>(i)});
    require(buffer.scans.size()==3,"LiDAR backlog is unbounded");
    SyncPackage package;
    require(buffer.take(package,10.7),"Fresh covered scan not selected");
    require(std::abs(package.cloud_end_time-10.6)<1e-8,"Oldest scan consumed instead of newest");
    require(package.lidar_tags == Vec<uint8_t>{5},"Selected scan did not retain its LiDAR tags");
    require(package.imus.size()>=120,"IMU samples belonging to skipped scans were lost");
    require(buffer.dropped_scans==5,"Coalesced scans not counted");

    SensorBuffer coverage; imu(coverage,20.,20.25);
    coverage.pushScan(cloud(),20.,20.1); coverage.pushScan(cloud(),20.1,20.2);
    coverage.pushScan(cloud(),20.2,20.3);
    require(coverage.take(package,20.25),"Newer uncovered scan blocked an older covered scan");
    require(std::abs(package.cloud_end_time-20.2)<1e-8 && coverage.scans.size()==1,
            "IMU coverage boundary not respected");
    require(!coverage.take(package,20.28),"Scan processed without end IMU coverage");
    imu(coverage,20.255,20.4);
    require(coverage.take(package,20.4),"Pending scan did not resume after IMU arrived");
    SensorBuffer stale; imu(stale,30.,30.4); stale.pushScan(cloud(),30.,30.1);
    require(!stale.take(package,31.),"Stale scan admitted to processing");
    require(stale.imus.size()>50,"Rejecting a stale cloud discarded propagation history");
    double late=32.; stale.pushImu(IMUData(V3D(0,0,1),V3D::Zero(),late));
    require(stale.reset_required,"IMU outage did not invalidate continuity");
    stale.reset_required=false; double rewind=1.;
    stale.pushImu(IMUData(V3D(0,0,1),V3D::Zero(),rewind));
    require(stale.reset_required && stale.imus.size()==1,"Clock rewind retained old IMU history");

    // IMU propagation across skipped scans must integrate every sample,
    // rather than extrapolating the newest scan's acceleration over the gap.
    Config cfg; auto filter=std::make_shared<IESKF>(); IMUProcessor processor(cfg,filter);
    SyncPackage initial;
    for(int i=0;i<=1020;++i) {double time=i*.005;initial.imus.emplace_back(V3D(0,0,1),V3D::Zero(),time);}
    initial.cloud_end_time=5.1;
    require(processor.initialize(initial),"Stationary fixture failed IMU initialization");
    SensorBuffer skipped; imu(skipped,5.105,5.8,V3D(1./9.81,0,1));
    for (int i=0; i<7; ++i)
        skipped.pushScan(cloud(),5.1+i*.1,5.1+(i+1)*.1);
    require(skipped.take(package,5.8),"Skipped-scan fixture failed synchronization");
    require(imuCoversScanGap(package,5.1,1.0,.05),"Continuous IMU did not cover the dropped scans");
    require(!imuCoversScanGap(package,5.1,.5,.05),"Motion beyond the bridge limit was accepted");
    SyncPackage interrupted=package;
    interrupted.imus.erase(interrupted.imus.begin()+25,interrupted.imus.begin()+45);
    require(!imuCoversScanGap(interrupted,5.1,1.0,.05),"Interrupted IMU data covered a scan gap");
    interrupted=package;
    interrupted.imus.resize(interrupted.imus.size()-20);
    require(!imuCoversScanGap(interrupted,5.1,1.0,.05),"Early-ending IMU data covered a scan gap");
    processor.undistort(package);
    require(std::abs(filter->x().v.x()-.6975)<.002,"Skipping LiDAR scans broke full-interval IMU integration");
    require(std::abs(filter->x().v.z())<1e-8,"Skipped interval changed gravity compensation");
    SensorClock sensor_clock;
    SensorBuffer wall_timed_inputs;
    constexpr double epoch = 1795163095.;
    require(sensor_clock.observe(epoch,50.) == 0.,"Clock initialization reported a step");
    auto sample = [&](double steady, double wall_step) {
        const double wall = epoch + (steady-50.) + wall_step;
        sensor_clock.observe(wall,steady);
        double timestamp = sensor_clock.toSensor(wall);
        require(sensor_clock.currentEpoch(timestamp,timestamp,timestamp),"Current IMU packet rejected");
        wall_timed_inputs.pushImu(IMUData(V3D(0,0,1),V3D::Zero(),timestamp));
    };
    for (int i=0; i<70; ++i) {
        const double step = i<20 ? 0. : (i<45 ? .516 : .020);
        sample(50.+i*.005,step);
        if (i == 15 || i == 39 || i == 69) {
            const double wall = epoch + i*.005 + step;
            const double start = sensor_clock.toSensor(wall-.055);
            const double end = sensor_clock.toSensor(wall-.005);
            const double now = sensor_clock.toSensor(wall);
            require(sensor_clock.currentEpoch(start,end,now),"Current LiDAR frame rejected after a clock step");
            wall_timed_inputs.pushScan(cloud(),start,end);
            require(wall_timed_inputs.take(package,now),"LiDAR lost IMU synchronization after a wall step");
            require(std::abs(package.cloud_end_time-(epoch+i*.005-.005))<1e-5,
                    "Clock step changed the scan's integration time");
        }
        if (i == 20) {
            const double old_lidar = sensor_clock.toSensor(epoch+.025);
            require(!sensor_clock.currentEpoch(old_lidar,old_lidar+.620,epoch+.110),
                    "Scan spanning a forward wall step was accepted");
        }
        if (i == 45) {
            const double old_imu = sensor_clock.toSensor(epoch+.220+.516);
            require(!sensor_clock.currentEpoch(old_imu,old_imu,epoch+.225),
                    "Delayed IMU from the previous wall epoch was accepted");
        }
    }
    require(!wall_timed_inputs.reset_required,"Wall clock steps reset continuous IMU history");
    require(std::abs(wall_timed_inputs.last_imu-(epoch+.345))<1e-5,
            "Wall clock steps changed the IMU integration interval");
    require(std::abs(sensor_clock.toWall(wall_timed_inputs.last_imu)-(epoch+.365))<1e-5,
            "Continuous time was not converted back to the current ROS epoch");
    sample(50.5,.020);
    require(wall_timed_inputs.reset_required,"Clock compensation concealed a genuine IMU outage");
    std::cout<<"PASS bounded queue, newest covered scan, preserved IMU integration, stale scans, outage/rewind\n";
}
