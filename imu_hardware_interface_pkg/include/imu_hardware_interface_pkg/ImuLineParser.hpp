// Parser for the text lines sent by the ESP32: "t,ax,ay,az,gx,gy,gz\n".
// IMU = Inertial Measurement Unit. t is the ESP32 time in ms since boot (32 bit),
// accelerations are in m/s^2 and angular velocities in rad/s. No ROS dependency.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace imuhardware {

struct ImuSample {
    double timestamp_s = 0.0;  // ESP32 time in seconds since boot, 32 bit wrap already unwrapped
    double angular_velocity[3] = {0.0, 0.0, 0.0};     // x, y, z in rad/s
    double linear_acceleration[3] = {0.0, 0.0, 0.0};  // x, y, z in m/s^2
};

class ImuLineParser {
public:
    // Adds raw serial bytes. Complete lines are parsed, the incomplete rest is kept.
    void append(std::string_view data);

    // Returns the newest valid sample parsed since the last call, if there is one.
    std::optional<ImuSample> take_latest_sample();

    std::size_t dropped_lines() const { return dropped_lines_; }

private:
    std::optional<ImuSample> parse_line(std::string_view line);
    double unwrap_timestamp_ms(std::uint32_t raw_ms);

    std::string buffer_;
    std::optional<ImuSample> latest_sample_;
    std::size_t dropped_lines_ = 0;
    std::uint32_t last_raw_ms_ = 0;
    std::uint64_t wrap_count_ = 0;
};

} // namespace imuhardware
