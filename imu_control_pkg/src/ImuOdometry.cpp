#include "imu_control_pkg/ImuOdometry.hpp"

#include <cmath>

namespace imucontrol {

void ImuOdometry::reset(std::size_t calibration_samples, std::size_t settle_samples) {
    *this = ImuOdometry();
    calibration_samples_ = calibration_samples;
    settle_remaining_ = settle_samples;
}

bool ImuOdometry::is_calibrated() const {
    return settle_remaining_ == 0 && calibration_count_ >= calibration_samples_;
}

const OdometryState & ImuOdometry::state() const {
    return state_;
}

bool ImuOdometry::update(double accel_x, double accel_y, double gyro_z, double time_s) {
    if (settle_remaining_ > 0) {
        --settle_remaining_;
        return false;
    }
    if (!is_calibrated()) {
        // Running mean of the samples taken at rest.
        ++calibration_count_;
        const double weight = 1.0 / static_cast<double>(calibration_count_);
        bias_accel_x_ += (accel_x - bias_accel_x_) * weight;
        bias_accel_y_ += (accel_y - bias_accel_y_) * weight;
        bias_gyro_z_ += (gyro_z - bias_gyro_z_) * weight;
        last_time_s_ = time_s;
        has_last_time_ = true;
        return false;
    }

    const double dt = time_s - last_time_s_;
    last_time_s_ = time_s;
    if (!has_last_time_ || dt <= 0.0) {
        has_last_time_ = true;
        return false;
    }

    // Body frame -> odometry frame with the yaw of the previous step, then integrate.
    state_.yaw_rate = gyro_z - bias_gyro_z_;
    const double body_ax = accel_x - bias_accel_x_;
    const double body_ay = accel_y - bias_accel_y_;
    const double cos_yaw = std::cos(state_.yaw);
    const double sin_yaw = std::sin(state_.yaw);
    state_.vx += (cos_yaw * body_ax - sin_yaw * body_ay) * dt;
    state_.vy += (sin_yaw * body_ax + cos_yaw * body_ay) * dt;
    state_.x += state_.vx * dt;
    state_.y += state_.vy * dt;
    state_.yaw += state_.yaw_rate * dt;
    return true;
}

} // namespace imucontrol
