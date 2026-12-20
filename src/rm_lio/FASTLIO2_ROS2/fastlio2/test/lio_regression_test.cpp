#include "map_builder/ieskf.h"
#include "map_builder/flat_ground.h"
#include "map_builder/planar_projection.h"
#include "map_builder/reinitialization.h"
#include <iostream>
#include <stdexcept>

static void require(bool condition,const char *message)
{if(!condition)throw std::runtime_error(message);}

static void levelFloorTest(const M3D &mount)
{
    constexpr double floor_height = .025;
    const V3D imu_origin(.011, .207, .283);
    State state;
    state.r_il = M3D::Identity();
    state.t_il = V3D(-.011, -.02329, .04412);
    const M3D tilt = Eigen::AngleAxisd(.026, V3D::UnitX()).toRotationMatrix();
    state.r_wi = tilt * mount;
    state.t_wi = tilt * imu_origin;
    FlatGround flat_ground(mount, imu_origin, std::nullopt);
    CloudType floor;
    for (int i = -10; i <= 10; ++i) {
        for (int j = -10; j <= 10; ++j) {
            const V3D base(i * .25, j * .25, floor_height);
            const V3D lidar = mount.transpose() * (base - imu_origin) - state.t_il;
            PointType p{};
            p.getVector3fMap() = lidar.cast<float>();
            floor.push_back(p);
        }
    }
    const auto ground = flat_ground.observe(floor, state);
    require(ground.has_value(), "Well-supported horizontal floor rejected");
    const auto empty = flat_ground.observe(CloudType{}, state);
    require(!empty, "Empty cloud supplied a ground constraint");
    flat_ground.initialize(state, *ground);
    require((state.r_wi * mount.transpose() - M3D::Identity()).norm() < 1e-6,
            "Ground reference retained the initial IMU tilt");
    require(flat_ground.height() && std::abs(*flat_ground.height() - floor_height) < 1e-6,
            "Ground datum did not preserve measured floor height");
    state.t_wi.z() += .09;
    const auto elevated = flat_ground.observe(floor, state);
    require(elevated.has_value(), "A bounded vertical error lost the supported floor");
    require(std::abs(elevated->world_height - floor_height) < 1e-6,
            "The floor datum floated with the erroneous vertical estimate");
    flat_ground.initialize(state, *elevated);
    require((state.t_wi - imu_origin).norm() < 1e-6,
            "Reinitialization did not restore the established floor datum");

    const V3D gyro(.05, .1, -.2);
    state.v = state.r_wi * gyro.cross(mount.transpose() * imu_origin);
    M21D H = M21D::Zero();
    V21D b = V21D::Zero();
    flat_ground.constrainVelocity(state, gyro, H, b);
    require(b.norm() < 1e-9 && H(14, 14) > 0.,
            "Rotating side-mounted IMU was mistaken for vertical chassis translation");
}

int main()
{
    IESKF filter;filter.P()=M21D::Identity()*.001;
    const M21D before=filter.P();
    filter.setLossFunction([](State &,SharedState &d){d.valid=false;});
    filter.setStopFunction([](const V21D &){return true;});
    require(!filter.update(),"Invalid scan accepted");
    require((filter.P()-before).norm()<1e-14,"Missing scan reset covariance");
    filter.setLossFunction([](State &,SharedState &d){d.valid=true;d.H=M12D::Identity()*100.;d.b=V12D::Zero();d.b(3)=-1.;});
    require(filter.update(),"Valid scan rejected");
    require(filter.x().t_wi.x()>0. && filter.P()(3,3)<before(3,3),"Valid observation did not update position and covariance");
    filter.x().t_wi.setZero();filter.P()=before;filter.setStopFunction([](const V21D &){return false;});
    filter.setLossFunction([](State &,SharedState &d){d.valid=d.iter_num==0;d.H=M12D::Identity()*100.;d.b=V12D::Zero();d.b(3)=-1.;});
    require(!filter.update(),"Partially invalid iteration accepted");
    require(filter.x().t_wi.norm()<1e-14 && (filter.P()-before).norm()<1e-14,"Failed iteration did not roll back to IMU prediction");
    // A level world point seen by a pitched, heaving body must reconstruct
    // exactly with the planar TF, including the initial height reference.
    const M3D full=(Eigen::AngleAxisd(.4,V3D::UnitZ())*Eigen::AngleAxisd(.12,V3D::UnitY())*Eigen::AngleAxisd(-.08,V3D::UnitX())).toRotationMatrix();
    const M3D planar=Eigen::AngleAxisd(.4,V3D::UnitZ()).toRotationMatrix();
    const V3D t_full(2.,3.,-.25),t_planar(2.,3.,0.),ground_world(4.,5.,-.30);
    const V3D body=full.transpose()*(ground_world-t_full);
    M3D r;V3D t;planarCloudTransform(full,t_full,planar,t_planar,-.30,r,t);
    const V3D reconstructed=planar*(r*body+t)+t_planar;
    require((reconstructed-V3D(4.,5.,0.)).norm()<1e-12,"Planar cloud/TF projection lost the level ground point");
    const M3D installation=Eigen::AngleAxisd(-.7854,V3D::UnitX()).toRotationMatrix();
    M3D initialized=installation;
    V3D position=V3D::Zero(),lever(.011,.207,.283),last_base(8.,-3.,.2);
    anchorInitializedPose(initialized,position,installation,lever,last_base,1.2);
    const M3D resumed_base=initialized*installation.transpose();
    require((position-resumed_base*lever-last_base).norm()<1e-12,"IMU reinitialization moved the odom origin");
    require(std::abs(std::atan2(resumed_base(1,0),resumed_base(0,0))-1.2)<1e-12,"IMU reinitialization reset yaw");
    require((initialized*installation.transpose()*V3D::UnitZ()-V3D::UnitZ()).norm()<1e-12,"Anchoring broke initialized gravity");
    levelFloorTest(installation);
    std::cout<<"PASS invalid covariance, valid update, failed iteration rollback, tilted/heaving body projection\n";
}
