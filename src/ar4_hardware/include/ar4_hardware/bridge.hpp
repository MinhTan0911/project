#pragma once
#include "protocol.hpp"
#include <cmath>

namespace ar4 {
// Encoder samples older than this are not measured feedback (Bridge, host snapshot, MksBus).
constexpr uint32_t sample_fresh_ms = 100;
constexpr size_t us_stamp_offset = 108; // feedback payload: per-joint sample time in us (u32), see protocol.hpp
struct Sample {
  double encoder{0};
  uint32_t stamp{0};
  uint16_t fault{0};
  bool valid{false};
  uint32_t stamp_us{0}; // when the encoder reply was read, us on the PC clock; 0 = not measured (mock)
};
struct Bus {
  virtual ~Bus() = default;
  virtual void tick(uint32_t now) = 0;
  virtual Sample sample(size_t i) const = 0;
  // target: axis position; velocity: the trajectory's axis speed at that point (axis units/s)
  virtual bool command(const std::array<double, joints> &target, const std::array<double, joints> &velocity) = 0;
  virtual void stop() = 0;
  virtual bool stopped() const = 0;
  virtual bool verified() const = 0;
};
// Deliberately inert until official protocol + captured replies are supplied.
struct UnverifiedBus final : Bus {
  void tick(uint32_t) override {}
  Sample sample(size_t) const override {
    return {0, 0, uint16_t(Fault::unverified), false};
  }
  bool command(const std::array<double, joints> &, const std::array<double, joints> &) override { return false; }
  void stop() override {}
  bool stopped() const override { return false; }
  bool verified() const override { return false; }
};
class Bridge {
  Bus &bus_;
  uint32_t session_{0}, seq_{0}, feedback_seq_{0}, last_command_{0},
      expires_{0};
  bool armed_{false}, homed_{false};
  uint8_t limits_{0};
  bool estop_{false};
  Fault fault_{Fault::none};
  bool measured(uint32_t now) const {
    for (size_t i = 0; i < joints; ++i) {
      auto s = bus_.sample(i);
      if (!s.valid || s.fault || !std::isfinite(s.encoder) ||
          !fresh(now, s.stamp, sample_fresh_ms))
        return false;
    }
    return true;
  }

public:
  explicit Bridge(Bus &bus, bool mock_homed = false)
      : bus_(bus), homed_(mock_homed) {}
  void trip(Fault f) {
    if (fault_ == Fault::none) {
      fault_ = f;
      bus_.stop();
    }
    armed_ = false;
  }
  void inputs(uint8_t limits, bool estop) {
    limits_ = limits;
    estop_ = estop;
    if (estop)
      trip(Fault::estop);
    else if (limits)
      trip(Fault::limit);
  }
  bool armed() const { return armed_; }
  Fault fault() const { return fault_; }
  void tick(uint32_t now) {
    bus_.tick(now);
    if (armed_ && !measured(now))
      trip(Fault::stale);
    if (armed_ &&
        (!fresh(now, last_command_, 150) || int32_t(expires_ - now) <= 0))
      trip(Fault::host_timeout);
  }
  Frame receive(const Frame &f, uint32_t now) {
    Frame r;
    r.type = Type::ack;
    r.session = session_;
    r.sequence = f.sequence;
    auto reject = [&](Fault e) {
      r.type = Type::nack;
      r.payload[0] = uint8_t(e);
      return r;
    };
    if (f.type == Type::hello) {
      // A hello always cancels motion, never clears latched faults or homing.
      armed_ = false;
      bus_.stop();
      if (!f.session || f.sequence != 0)
        return reject(Fault::session);
      if (session_ && f.session != session_) {
        trip(Fault::session);
        return reject(Fault::session);
      }
      // Duplicate HELLO is idempotent: never reset the replay fence.
      session_ = f.session;
      r.session = session_;
      return r;
    }
    if (!session_ || f.session != session_)
      return reject(Fault::session);
    if (f.sequence <= seq_)
      return reject(Fault::sequence); // reconnect before uint32 wrap
    seq_ = f.sequence;
    if (f.type == Type::stop) {
      armed_ = false;
      bus_.stop();
      return r;
    }
    if (f.type != Type::arm && f.type != Type::setpoint)
      return reject(Fault::invalid);
    if (int32_t(f.deadline - now) <= 0 || uint32_t(f.deadline - now) > 100) {
      trip(Fault::expired);
      return reject(Fault::expired);
    }
    if (fault_ != Fault::none)
      return reject(fault_);
    if (!bus_.verified())
      return reject(Fault::unverified);
    if (!homed_ || limits_ || estop_ || !measured(now))
      return reject(Fault::not_ready);
    if (f.type == Type::arm) {
      armed_ = true;
      last_command_ = now;
      expires_ = f.deadline;
      return r;
    }
    if (!armed_)
      return reject(Fault::not_ready);
    std::array<double, joints> target{}, velocity{};
    for (size_t i = 0; i < joints; ++i) {
      target[i] = get_double(&f.payload[i * 8]);
      velocity[i] = get_double(&f.payload[48 + i * 8]);
      if (!std::isfinite(target[i]) || !std::isfinite(velocity[i])) {
        trip(Fault::invalid);
        return reject(Fault::invalid);
      }
    }
    if (!bus_.command(target, velocity)) {
      trip(Fault::driver);
      return reject(Fault::driver);
    }
    last_command_ = now;
    expires_ = f.deadline;
    return r;
  }
  Frame feedback(uint32_t now) {
    Frame f;
    f.type = Type::feedback;
    f.session = session_;
    f.sequence = ++feedback_seq_;
    f.deadline = now;
    for (size_t i = 0; i < joints; ++i) {
      auto s = bus_.sample(i);
      auto p = &f.payload[15 * i];
      put_double(p, s.encoder);
      put32(p + 8, s.stamp);
      p[12] = uint8_t(s.fault);
      p[13] = uint8_t(s.fault >> 8);
      p[14] = s.valid;
      put32(&f.payload[us_stamp_offset + 4 * i], s.stamp_us);
    }
    f.payload[90] = limits_;
    f.payload[91] = estop_;
    f.payload[92] = homed_;
    f.payload[93] = armed_;
    f.payload[94] = uint8_t(fault_);
    f.payload[95] = bus_.stopped();
    put32(&f.payload[96], seq_);
    return f;
  }
};
} // namespace ar4
