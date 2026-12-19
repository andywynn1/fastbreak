// Line-based serial port for the Pico's USB CDC. POSIX termios, so it works
// on macOS and Linux.
#pragma once

#include <string>

namespace fb {

class SerialPort {
public:
    ~SerialPort();

    bool open(const std::string& path);  // e.g. /dev/cu.usbmodem1101
    void close();
    bool isOpen() const { return fd_ >= 0; }

    bool writeLine(const std::string& line);  // line must end in '\n'

    // Reads one line without the '\n'. Returns false on timeout or error.
    bool readLine(std::string& out, int timeoutMs);

private:
    int fd_ = -1;
    std::string pending_;  // bytes read but not yet returned as a line
};

}  // namespace fb
