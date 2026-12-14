#include "imu_hardware_interface_pkg/ImuLineParser.hpp"

#include <charconv>
#include <cmath>
#include <limits>

namespace imuhardware {

namespace {

constexpr std::size_t field_count = 7;
constexpr std::size_t max_line_length = 256;
constexpr char field_separator = ',';
constexpr char line_end = '\n';
constexpr char carriage_return = '\r';
constexpr double milliseconds_per_second = 1000.0;
constexpr std::uint64_t counter_range = std::uint64_t{1} << 32;
constexpr std::uint32_t half_counter_range = std::uint32_t{1} << 31;

// Parses a whole field as a finite number. Returns false for empty, partial or non-finite input.
bool parse_number(std::string_view field, double & value) {
    const char * end = field.data() + field.size();
    const auto result = std::from_chars(field.data(), end, value);
    return result.ec == std::errc() && result.ptr == end && std::isfinite(value);
}

} // namespace

void ImuLineParser::append(std::string_view data) {
    buffer_.append(data);

    std::size_t start = 0;
    std::size_t end = buffer_.find(line_end, start);
    while (end != std::string::npos) {
        std::string_view line(buffer_.data() + start, end - start);
        if (!line.empty() && line.back() == carriage_return) {
            line.remove_suffix(1);
        }
        if (auto sample = parse_line(line)) {
            latest_sample_ = sample;
        } else {
            ++dropped_lines_;
        }
        start = end + 1;
        end = buffer_.find(line_end, start);
    }
    buffer_.erase(0, start);

    // A line that never ends would grow the buffer forever: drop it.
    if (buffer_.size() > max_line_length) {
        buffer_.clear();
        ++dropped_lines_;
    }
}

std::optional<ImuSample> ImuLineParser::take_latest_sample() {
    auto sample = latest_sample_;
    latest_sample_.reset();
    return sample;
}

std::optional<ImuSample> ImuLineParser::parse_line(std::string_view line) {
    double values[field_count] = {};
    std::size_t count = 0;
    while (count < field_count) {
        const std::size_t separator = line.find(field_separator);
        const std::string_view field = line.substr(0, separator);
        if (!parse_number(field, values[count])) {
            return std::nullopt;
        }
        ++count;
        if (separator == std::string_view::npos) {
            line = {};
            break;
        }
        line.remove_prefix(separator + 1);
        if (count == field_count) {
            return std::nullopt;  // more than seven fields
        }
    }
    if (count != field_count) {
        return std::nullopt;
    }

    // The timestamp must be a whole number that fits 32 bit.
    const double raw = values[0];
    if (raw < 0.0 || raw > std::numeric_limits<std::uint32_t>::max() || raw != std::floor(raw)) {
        return std::nullopt;
    }

    ImuSample sample;
    sample.timestamp_s = unwrap_timestamp_ms(static_cast<std::uint32_t>(raw)) /
                         milliseconds_per_second;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        sample.linear_acceleration[axis] = values[1 + axis];
        sample.angular_velocity[axis] = values[4 + axis];
    }
    return sample;
}

double ImuLineParser::unwrap_timestamp_ms(std::uint32_t raw_ms) {
    // A big step backwards means the 32 bit counter wrapped around.
    if (raw_ms < last_raw_ms_ && last_raw_ms_ - raw_ms > half_counter_range) {
        ++wrap_count_;
    }
    last_raw_ms_ = raw_ms;
    return static_cast<double>(wrap_count_ * counter_range + raw_ms);
}

} // namespace imuhardware
