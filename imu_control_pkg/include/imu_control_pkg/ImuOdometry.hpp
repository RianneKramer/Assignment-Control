// Planar odometry from IMU (Inertial Measurement Unit) samples, no ROS dependency.
// Like the dummy plugin it integrates every cycle: yaw += gyro_z * dt, velocity += accel * dt,
// position += velocity * dt. The first samples (sensor at rest) are averaged as bias, which also
// removes gravity from a flat-mounted sensor. Dead reckoning drifts; treat it as a rough estimate.
#pragma once

#include <cstddef>

namespace imucontrol {

struct OdometryState {
    double x = 0.0;      // m, in the odometry frame
    double y = 0.0;      // m
    double yaw = 0.0;    // rad
    double vx = 0.0;     // m/s, odometry frame
    double vy = 0.0;     // m/s
    double yaw_rate = 0.0;  // rad/s
};

class ImuOdometry {
public:
    // Restart: forget the state and the bias, ignore the next settle_samples samples (readings still
    // shift right after startup), then calibrate on the calibration_samples after those.
    void reset(std::size_t calibration_samples, std::size_t settle_samples = 0);

    // Feed one sample (body frame accel in m/s^2, gyro z in rad/s, sample time in s).
    // Returns true when the state was updated (false while calibrating or for the first sample).
    bool update(double accel_x, double accel_y, double gyro_z, double time_s);

    bool is_calibrated() const;
    const OdometryState & state() const;

private:
    OdometryState state_;
    std::size_t calibration_samples_ = 0;
    std::size_t calibration_count_ = 0;
    std::size_t settle_remaining_ = 0;
    double bias_accel_x_ = 0.0;
    double bias_accel_y_ = 0.0;
    double bias_gyro_z_ = 0.0;
    bool has_last_time_ = false;
    double last_time_s_ = 0.0;
};

} // namespace imucontrol
