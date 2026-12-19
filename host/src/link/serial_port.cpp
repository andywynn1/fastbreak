#include "link/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace fb {

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string& path) {
    close();
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
        close();
        return false;
    }
    cfmakeraw(&tio);  // USB CDC ignores the baud rate, raw bytes only
    cfsetspeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
        close();
        return false;
    }
    pending_.clear();
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

bool SerialPort::writeLine(const std::string& line) {
    if (fd_ < 0) return false;
    size_t done = 0;
    while (done < line.size()) {
        ssize_t n = ::write(fd_, line.data() + done, line.size() - done);
        if (n < 0) return false;  // TODO: retry on EAGAIN
        done += static_cast<size_t>(n);
    }
    return true;
}

bool SerialPort::readLine(std::string& out, int timeoutMs) {
    if (fd_ < 0) return false;
    for (;;) {
        size_t nl = pending_.find('\n');
        if (nl != std::string::npos) {
            out = pending_.substr(0, nl);
            pending_.erase(0, nl + 1);
            return true;
        }
        pollfd p{fd_, POLLIN, 0};
        if (poll(&p, 1, timeoutMs) <= 0) return false;
        char buf[256];
        ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n <= 0) return false;  // port gone or nothing read
        pending_.append(buf, static_cast<size_t>(n));
        if (pending_.size() > 1024) pending_.clear();  // junk with no newline
    }
}

}  // namespace fb
