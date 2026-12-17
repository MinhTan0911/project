#pragma once
#include "mks_bus.hpp"
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace ar4 {
// Raw 8N1 serial (Teensy USB CDC passthrough, /dev/ttyACM0). Baud only matters for a real UART.
class SerialPort final : public Transport {
  int fd_{-1};

public:
  explicit SerialPort(const std::string &path) {
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
      throw std::runtime_error("cannot open " + path);
    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
      ::close(fd_);
      throw std::runtime_error("tcgetattr " + path);
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
      ::close(fd_);
      throw std::runtime_error("tcsetattr " + path);
    }
    tcflush(fd_, TCIOFLUSH);
  }
  ~SerialPort() override {
    if (fd_ >= 0)
      ::close(fd_);
  }
  SerialPort(const SerialPort &) = delete;
  SerialPort &operator=(const SerialPort &) = delete;

  bool write(const std::vector<uint8_t> &b) override {
    size_t done = 0;
    while (done < b.size()) {
      const ssize_t n = ::write(fd_, b.data() + done, b.size() - done);
      if (n > 0) {
        done += size_t(n);
        continue;
      }
      if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
        return false; // device gone (USB unplugged)
      pollfd p{fd_, POLLOUT, 0};
      if (::poll(&p, 1, 20) <= 0)
        return false;
    }
    return true;
  }
  size_t read(uint8_t *p, size_t n) override {
    const ssize_t r = ::read(fd_, p, n);
    return r > 0 ? size_t(r) : 0;
  }
  uint32_t now() override {
    return uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
  }
  uint32_t now_us() override {
    return uint32_t(std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
  }
  void wait(uint32_t ms) override { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
};
} // namespace ar4
