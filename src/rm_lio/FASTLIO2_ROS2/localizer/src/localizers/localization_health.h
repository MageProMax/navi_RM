#pragma once
#include <atomic>
#include <cmath>

inline bool localizationHealthy(double now,double scan_stamp,double accepted_stamp,
                                double scan_timeout,double registration_timeout)
{
    const double scan_age=now-scan_stamp, accepted_age=now-accepted_stamp;
    return std::isfinite(now) && std::isfinite(scan_stamp) && std::isfinite(accepted_stamp) &&
        scan_stamp>=0. && accepted_stamp>=0. && scan_age>=-.05 && scan_age<=scan_timeout &&
        accepted_age>=-.05 && accepted_age<=registration_timeout;
}

// Registration updates and map resets share the operation mutex. The health
// publisher and relocalization service can read the confirmed stamp concurrently.
class RegistrationReadiness
{
public:
    double confirmedStamp() const { return confirmed_stamp_.load(); }

    void reset()
    {
        confirmed_stamp_.store(-1.);
        last_candidate_ = -1.;
        consecutive_ = 0;
    }

    void observe(bool accepted, double now, double stamp,
                 double registration_timeout, int required)
    {
        if (stamp < last_candidate_) reset();
        const double age = now - stamp;
        if (!accepted || !std::isfinite(age) || stamp < 0. || age < -.05 || age > registration_timeout) {
            consecutive_ = 0;
            return;
        }
        if (stamp == last_candidate_) return;
        if (stamp - last_candidate_ > registration_timeout) consecutive_ = 0;
        const double confirmed = confirmedStamp();
        const bool tracking = confirmed >= 0. && now >= confirmed - .05 &&
                              now - confirmed <= registration_timeout;
        last_candidate_ = stamp;
        if (tracking || ++consecutive_ >= required) {
            confirmed_stamp_.store(stamp);
            consecutive_ = 0;
        }
    }

private:
    std::atomic<double> confirmed_stamp_{-1.};
    double last_candidate_ = -1.;
    int consecutive_ = 0;
};
