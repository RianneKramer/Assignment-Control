// Thin wrapper around a POSIX serial port (termios): raw 8N1, no flow control, non-blocking reads.
#pragma once

#include <string>

namespace imuhardware {

class SerialPort {
public:
    SerialPort() = default;
    ~SerialPort();
    SerialPort(const SerialPort &) = delete;
    SerialPort & operator=(const SerialPort &) = delete;

    // Opens and configures the port. On failure returns false and sets error_message().
    bool open(const std::string & path, int baud_rate);
    void close();
    bool is_open() const { return file_descriptor_ >= 0; }

    // Throws away bytes that are waiting in the input queue.
    void flush_input();

    // Appends all available bytes to data without blocking. Returns false if the port is lost.
    bool read_available(std::string & data);

    const std::string & error_message() const { return error_message_; }

private:
    int file_descriptor_ = -1;
    std::string error_message_;
};

} // namespace imuhardware
