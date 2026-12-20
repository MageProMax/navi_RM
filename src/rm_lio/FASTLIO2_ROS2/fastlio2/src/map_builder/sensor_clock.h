#pragma once

#include <cmath>
#include <limits>

// The unsynchronized Livox driver stamps both streams with host wall time.
// Preserve physical intervals when that clock steps, and convert back to the
// current ROS epoch when publishing TF and messages.
class SensorClock
{
public:
    double observe(double wall, double steady)
    {
        const double wall_minus_steady = wall - steady;
        if (!std::isfinite(reference_)) {
            reference_ = wall_minus_steady;
        }
        const double next_offset = wall_minus_steady - reference_;
        const double step = next_offset - offset_;
        if (std::abs(step) < .025) {
            return 0.0;
        }
        offset_ = next_offset;
        last_step_time_ = toSensor(wall);
        return step;
    }

    double toSensor(double wall) const { return wall - offset_; }
    double toWall(double sensor) const { return sensor + offset_; }

    bool currentEpoch(double start, double end, double now) const
    {
        // Discard packets buffered across the step, including any LiDAR
        // frame whose first and last returns were stamped in different epochs.
        return start >= last_step_time_ - .02 && end <= now + .05;
    }

private:
    double reference_ = std::numeric_limits<double>::quiet_NaN();
    double last_step_time_ = -std::numeric_limits<double>::infinity();
    double offset_ = 0.0;
};
