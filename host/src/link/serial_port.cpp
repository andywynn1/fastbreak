#include "link/serial_port.hpp"

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace fb {

namespace {

constexpr size_t kMaxPending = 1024;  // drop junk that never ends in '\n'
constexpr int kWriteTimeoutMs = 100;  // give up if the Pico stops reading

}  // namespace

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string& path) {
    close();
    // Non-blocking so open() can't hang. poll() does the waiting.
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
        close();
        return false;
    }
    cfmakeraw(&tio);            // raw bytes, no echo, no line editing
    cfsetspeed(&tio, B115200);  // USB CDC ignores the baud rate
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag |= HUPCL;       // drop DTR on close so the Pico sees us leave
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
        close();
        return false;
    }
    tcflush(fd_, TCIOFLUSH);  // throw away anything left from before
    pending_.clear();
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    pending_.clear();
}

bool SerialPort::writeLine(const std::string& line) {
    if (fd_ < 0) return false;
    size_t done = 0;
    while (done < line.size()) {
        ssize_t n = ::write(fd_, line.data() + done, line.size() - done);
        if (n > 0) {
            done += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            // The OS buffer is full. Wait until it has room, but not forever.
            pollfd p{fd_, POLLOUT, 0};
            if (poll(&p, 1, kWriteTimeoutMs) <= 0) return false;
            if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return false;
            continue;
        }
        return false;  // port unplugged or other error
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
            // The Pico SDK sends "\r\n". Strip the '\r'.
            if (!out.empty() && out.back() == '\r') out.pop_back();
            return true;
        }

        pollfd p{fd_, POLLIN, 0};
        int r = poll(&p, 1, timeoutMs);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) return false;  // timeout or error
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            close();  // Pico unplugged, so isOpen() turns false
            return false;
        }

        char buf[256];
        ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
        if (n <= 0) {
            close();  // read of 0 on a tty means the device went away
            return false;
        }
        pending_.append(buf, static_cast<size_t>(n));
        if (pending_.size() > kMaxPending) pending_.clear();
    }
}

}  // namespace fb
