#include "imu_hardware_interface_pkg/SerialPort.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace imuhardware {

namespace {

constexpr std::size_t read_chunk_size = 512;

// Returns false for a baud rate that is not supported.
bool to_speed(int baud_rate, speed_t & speed) {
    switch (baud_rate) {
        case 9600: speed = B9600; return true;
        case 19200: speed = B19200; return true;
        case 38400: speed = B38400; return true;
        case 57600: speed = B57600; return true;
        case 115200: speed = B115200; return true;
        case 230400: speed = B230400; return true;
        case 460800: speed = B460800; return true;
        case 921600: speed = B921600; return true;
        default: return false;
    }
}

std::string describe_errno(const std::string & action, const std::string & path) {
    std::string message = action + " '" + path + "': " + std::strerror(errno);
    if (errno == EACCES) {
        message += " (permission denied: is the user in the 'dialout' group?)";
    }
    return message;
}

} // namespace

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string & path, int baud_rate) {
    close();
    speed_t speed = B115200;
    if (!to_speed(baud_rate, speed)) {
        error_message_ = "unsupported baud rate " + std::to_string(baud_rate);
        return false;
    }

    file_descriptor_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (file_descriptor_ < 0) {
        error_message_ = describe_errno("cannot open", path);
        return false;
    }

    termios settings{};
    if (tcgetattr(file_descriptor_, &settings) != 0) {
        error_message_ = describe_errno("cannot read settings of", path);
        close();
        return false;
    }
    cfmakeraw(&settings);  // raw mode, 8 data bits, no parity
    settings.c_cflag |= CLOCAL | CREAD;
    settings.c_cflag &= ~(CSTOPB | CRTSCTS);  // one stop bit, no flow control
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    cfsetspeed(&settings, speed);
    if (tcsetattr(file_descriptor_, TCSANOW, &settings) != 0) {
        error_message_ = describe_errno("cannot configure", path);
        close();
        return false;
    }
    flush_input();
    return true;
}

void SerialPort::close() {
    if (file_descriptor_ >= 0) {
        ::close(file_descriptor_);
        file_descriptor_ = -1;
    }
}

void SerialPort::flush_input() {
    if (is_open()) {
        tcflush(file_descriptor_, TCIFLUSH);
    }
}

bool SerialPort::read_available(std::string & data) {
    if (!is_open()) {
        error_message_ = "port is not open";
        return false;
    }
    char chunk[read_chunk_size];
    while (true) {
        const ssize_t count = ::read(file_descriptor_, chunk, sizeof(chunk));
        if (count > 0) {
            data.append(chunk, static_cast<std::size_t>(count));
            continue;
        }
        if (count == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
            return true;  // nothing more to read right now
        }
        if (errno == EINTR) {
            continue;
        }
        error_message_ = std::string("read failed: ") + std::strerror(errno);
        return false;
    }
}

} // namespace imuhardware
