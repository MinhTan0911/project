#pragma once
#include "bridge.hpp"
#include <algorithm>
namespace ar4 {
// Synthetic dynamics only: 1000 encoder units/rad, 1 rad/s, 4 rad/s^2.
// One delayed, outstanding bus read; bounded retry, round-robin six drivers.
class MockBus final : public Bus {
  std::array<double, joints> position_{}, velocity_{}, target_{}, pending_{};
  std::array<Sample, joints> samples_{};
  uint32_t last_{0}, request_at_{0}, apply_at_{0};
  size_t polling_{0};
  unsigned retries_{0};
  bool pending_command_{false}, stopped_{true};
  uint32_t stop_at_{0};

public:
  explicit MockBus(std::array<double, joints> initial = {})
      : position_(initial), target_(initial), pending_(initial) {}
  int missing_driver{-1};
  bool bus_down{false};
  bool verified() const override { return true; }
  Sample sample(size_t i) const override { return samples_[i]; }
  bool command(const std::array<double, joints> &target, const std::array<double, joints> &) override {
    if (bus_down)
      return false;
    for (double v : target)
      if (!std::isfinite(v) || std::abs(v) > 3200)
        return false;
    pending_ = target;
    if (!pending_command_)
      apply_at_ = last_ + 10;
    pending_command_ = true;
    stopped_ = false;
    return true;
  }
  void stop() override {
    pending_command_ = false;
    if (bus_down) {
      stopped_ = false;
      return;
    }
    target_ = position_;
    velocity_.fill(0);
    stopped_ = true;
    stop_at_ = last_;
  }
  bool stopped() const override {
    if (!stopped_ || bus_down || missing_driver >= 0)
      return false;
    for (const auto &s : samples_)
      if (!s.valid || s.fault || int32_t(s.stamp - stop_at_) <= 0)
        return false;
    return true;
  }
  void tick(uint32_t now) override {
    const double dt = std::min(uint32_t(now - last_) * 0.001, 0.02);
    last_ = now;
    if (pending_command_ && int32_t(now - apply_at_) >= 0) {
      target_ = pending_;
      pending_command_ = false;
    }
    for (size_t i = 0; i < joints; ++i) {
      const double error = target_[i] - position_[i];
      const double desired = std::clamp(error * 15.0, -1000.0, 1000.0);
      velocity_[i] += std::clamp(desired - velocity_[i], -4000 * dt, 4000 * dt);
      const double step = velocity_[i] * dt;
      if (std::abs(step) > std::abs(error)) {
        position_[i] = target_[i];
        velocity_[i] = 0;
      } else
        position_[i] += step;
    }
    const bool lost = bus_down || int(polling_) == missing_driver;
    if (!lost && uint32_t(now - request_at_) >= 2) {
      samples_[polling_] = {position_[polling_], now, 0, true};
      polling_ = (polling_ + 1) % joints;
      request_at_ = now;
      retries_ = 0;
    } else if (lost && uint32_t(now - request_at_) >= 12) {
      request_at_ = now;
      if (retries_++ >= 1) {
        samples_[polling_].valid = false;
        samples_[polling_].fault = uint16_t(Fault::driver);
        polling_ = (polling_ + 1) % joints;
        retries_ = 0;
      }
    }
  }
};
} // namespace ar4
