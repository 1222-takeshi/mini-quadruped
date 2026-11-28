#include "posture.hpp"

#include <cmath>

namespace quadruped {

namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
}  // namespace

Tilt accel_tilt(double ax, double ay, double az) {
    return {std::atan2(-ax, std::sqrt(ay * ay + az * az)) * kRadToDeg,
            std::atan2(ay, az) * kRadToDeg};
}

void ComplementaryFilter::update(double ax, double ay, double az,
                                 double gyro_pitch_rate_dps,
                                 double gyro_roll_rate_dps, double dt_s) {
    const Tilt accel = accel_tilt(ax, ay, az);
    pitch_deg_ = alpha_ * (pitch_deg_ + gyro_pitch_rate_dps * dt_s) +
                 (1.0 - alpha_) * accel.pitch_deg;
    roll_deg_ = alpha_ * (roll_deg_ + gyro_roll_rate_dps * dt_s) +
                (1.0 - alpha_) * accel.roll_deg;
}

}  // namespace quadruped
