// Posture (pitch / roll) estimation from an accelerometer and gyro
// (host side, for later MPU-6050 use; see docs/POSTURE.md).
//
// Body frame: x forward, y left, z up. The accelerometer reads specific
// force in g, so a level robot at rest reads about (0, 0, +1).
//
// Angle signs (right-hand rule about the body axes):
//   pitch > 0: nose down      (rotation about +y)
//   roll  > 0: left side up   (rotation about +x)
//
// Gyro rates use the same signs: with sensor axes aligned to the body,
// gyro_pitch_rate = +gy and gyro_roll_rate = +gx, in deg/s.

#pragma once

namespace quadruped {

struct Tilt {
    double pitch_deg;
    double roll_deg;
};

// Tilt from one accelerometer sample [g], valid while gravity dominates:
//   pitch = atan2(-ax, sqrt(ay^2 + az^2)),  roll = atan2(ay, az)
Tilt accel_tilt(double ax, double ay, double az);

// Complementary filter. Each update computes, per axis:
//   angle = alpha * (angle + rate * dt) + (1 - alpha) * accel_angle
// The estimate starts at 0 / 0. The time constant is
// alpha * dt / (1 - alpha), about 1 s for alpha = 0.98 at dt = 20 ms.
// Rates are integrated per axis (small-angle approximation), and roll is
// not wrapped at +/-180 deg.
class ComplementaryFilter {
public:
    explicit ComplementaryFilter(double alpha = 0.98) : alpha_(alpha) {}

    void update(double ax, double ay, double az, double gyro_pitch_rate_dps,
                double gyro_roll_rate_dps, double dt_s);

    double pitch_deg() const { return pitch_deg_; }
    double roll_deg() const { return roll_deg_; }

private:
    double alpha_;
    double pitch_deg_ = 0.0;
    double roll_deg_ = 0.0;
};

}  // namespace quadruped
