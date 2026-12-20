#include "localizers/tracking_guard.h"
#include "localizers/localization_health.h"
#include <iostream>
#include <stdexcept>

Eigen::Matrix4f pose(float x, float y, float yaw)
{
    Eigen::Matrix4f result = Eigen::Matrix4f::Identity();
    result.block<3, 3>(0, 0) = Eigen::AngleAxisf(
        yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    result(0, 3) = x;
    result(1, 3) = y;
    return result;
}

void require(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

int main()
{
    constexpr double angle_limit = 0.1745329252;
    const auto origin = pose(0, 0, 0);
    const auto check = [&](const Eigen::Matrix4f &prediction,
                           const Eigen::Matrix4f &candidate, bool initial = false) {
        return checkTrackingCorrection(prediction, candidate, 0.30, angle_limit, initial);
    };
    require(check(origin, pose(0.1, 0.1, 0.05)).accepted, "small correction rejected");
    require(!check(origin, pose(1.0, 0, 0)).accepted, "translation jump accepted");
    require(!check(origin, pose(0, 0, 0.5)).accepted, "rotation jump accepted");
    // Moving several metres is legitimate if LIO predicts that movement.
    require(check(pose(5, 3, 1), pose(5.1, 3.05, 1.02)).accepted,
            "normal odometry motion treated as ICP jump");
    require(check(pose(0, 0, 3.13), pose(0, 0, -3.13)).accepted,
            "yaw wrapping treated as full rotation");
    require(check(origin, pose(10, 2, 1.5), true).accepted,
            "manual/initial relocalization cannot recover distant pose");
    auto invalid = origin;
    invalid(0, 3) = std::numeric_limits<float>::quiet_NaN();
    require(!check(origin, invalid, true).accepted, "invalid relocalization accepted");
    auto tilted = origin;
    tilted.block<3, 3>(0, 0) = Eigen::AngleAxisf(
        0.4, Eigen::Vector3f::UnitX()).toRotationMatrix();
    require(!check(origin, tilted).accepted, "roll jump accepted");
    require(localizationHealthy(10.,9.9,9.5,.5,2.),"fresh registration unhealthy");
    require(!localizationHealthy(10.,9.9,7.,.5,2.),"fresh TF concealed expired registration");
    require(!localizationHealthy(10.,9.,9.9,.5,2.),"stale scan concealed by recent registration");
    require(!localizationHealthy(10.,9.9,-1.,.5,2.),"uninitialized/replaced map reported ready");
    require(!localizationHealthy(5.,10.,10.,.5,2.),"clock rewind retained old health");
    require(!localizationHealthy(10.,10.1,10.,.5,2.),"future scan reported healthy");
    RegistrationReadiness readiness;
    auto match = [&](double stamp, bool accepted = true) {
        readiness.observe(accepted, stamp + .1, stamp, 2., 3);
    };
    match(5.); match(5.5); match(5.5);
    require(readiness.confirmedStamp() < 0., "duplicate scan released motion");
    match(6.);
    require(readiness.confirmedStamp() == 6., "stable startup did not release motion");
    match(6.5, false); match(7.);
    require(readiness.confirmedStamp() == 7., "isolated rejection interrupted healthy tracking");
    match(10.); match(10.5, false); match(11.); match(11.5, false);
    require(!localizationHealthy(11.6, 11.5, readiness.confirmedStamp(), .5, 2.),
            "intermittent matches re-enabled expired localization");
    match(12.); match(12.5); match(13.);
    require(readiness.confirmedStamp() == 13., "stable tracking did not restore motion");
    match(1.);
    require(readiness.confirmedStamp() < 0., "clock rewind reused tracking confirmations");
    readiness.reset();
    readiness.observe(true, 2.7, 2., 2., 1);
    require(readiness.confirmedStamp() == 2., "single-match configuration changed");
    StationaryReacquisition reacquisition;
    const auto anchor = pose(1.7, .95, .17);
    require(!check(origin, anchor).accepted, "Recovery-sized jump passed the normal tracking guard");
    require(!reacquisition.confirm(10., origin, origin, anchor, .58, .024, 4000) &&
        reacquisition.confirmations() == 0, "Low-overlap candidate seeded recovery");
    require(!reacquisition.confirm(10.5, origin, origin, anchor, .98, .009, 4000) &&
        reacquisition.confirmations() == 1, "First candidate must wait for independent scans");
    require(!reacquisition.confirm(10.5, origin, origin, anchor, .98, .009, 4000) &&
        reacquisition.confirmations() == 1, "One scan counted twice");
    const auto consistent = pose(1.72, .93, .18);
    require(!reacquisition.confirm(11.0, origin, origin, consistent, .97, .012, 4500) &&
        reacquisition.confirmations() == 2, "Consistent second scan did not seed recovery");
    require(reacquisition.confirm(11.5, origin, origin, consistent, .93, .017, 4300),
        "Three strong independent matches did not restore localization");
    require(!reacquisition.guess(13.1, origin) && reacquisition.confirmations() == 0,
        "An expired recovery seed was reused");
    require(!reacquisition.confirm(13.2, origin, origin, pose(2.5, .1, .15), .99, .009, 5000) &&
        reacquisition.confirmations() == 0, "An out-of-range candidate seeded recovery");
    std::cout << "Tracking correction, localization health and stationary reacquisition passed\n";
}
