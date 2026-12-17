#pragma once
// Real MKS backend: PC is the only RS485 master (through the Teensy safety passthrough).
// One outstanding request at a time; per axis: [F5 setpoint or stop] then [31 encoder read].
#include "bridge.hpp"
#include "mks_codec.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

namespace ar4 {
struct Transport {
  virtual ~Transport() = default;
  virtual bool write(const std::vector<uint8_t> &bytes) = 0; // whole frame in one write
  virtual size_t read(uint8_t *p, size_t n) = 0;             // non-blocking
  virtual uint32_t now() = 0;                                // ms, monotonic
  // us on the same clock, wraps after ~71 min (only differences are used); real ports override it
  virtual uint32_t now_us() { return now() * 1000u; }
  virtual void wait(uint32_t ms) = 0;
};

struct MksJoint {
  uint8_t addr{0};
  double ratio{0};      // motor turns per joint turn
  double home_rad{0};   // joint angle at the homing switch (axis = 0 after 0x91)
  int sign{0};          // joint/axis sign; 0 = take the one measured while homing
  uint16_t max_rpm{0};  // motor rpm cap for streamed setpoints
  uint8_t acc{0};       // MKS acc 0..255 for setpoints
  uint32_t home_timeout_ms{0};
  uint16_t zero_rpm{0}; // motor rpm for the post-home back-off
  double follow_rad{0}; // max |encoder - latest setpoint| while streaming (joint rad); 0 = off
  bool skip{false};     // not homed and never addressed: reported at joint 0, following its commands
  double counts_per_rad() const { return ratio * mks::counts_per_rev / (2 * M_PI); }
};

class MksBus final : public Bus {
public:
  static constexpr uint32_t reply_timeout_ms = 20; // blocking requests (homing, config)
  // tick(): robot replies took <= 6 ms (2026-11-13). A 20 ms wait let two lost replies on one axis age its
  // sample past stale_ms and trip the arm (runs 22/23); 10 ms leaves room to retry. Attempts x timeout per
  // axis and round = the old 2 x 20 ms, so a silent driver does not starve the others.
  static constexpr uint32_t stream_timeout_ms = 10;
  static constexpr unsigned stream_attempts = 4;
  static constexpr uint32_t read_every_ms = 40; // streaming encoder refresh; Bridge needs samples < 100 ms
  static constexpr uint32_t stale_ms = sample_fresh_ms; // Bridge limit: older samples mark the driver lost
  static constexpr double lead_s = 0.15;        // streamed F5 target horizon: > one F5 round per axis
  // Time to close a position error while holding or about to stop. Encoder samples reach a ~50 ms F5 round
  // 40-70 ms old: 0.05 s hunted in the sim (rpm +-12 % p90), 0.10 s +-2.4 %.
  static constexpr double correct_s = 0.10;
  // Same while travelling: keep the planned speed instead of chasing every encoder error. At 0.10 s the rpm
  // followed motor wobble, encoder nonlinearity and ms stamps (+-2 rpm at a constant 30 rpm, 2026-12-15 sim).
  static constexpr double cruise_s = 0.5;
  static constexpr double hold_s = 0.017; // half the time a streamed F5 speed holds (one F5 per axis per ~17-50 ms)

  MksBus(Transport &t, std::array<MksJoint, joints> j) : t_(t), j_(j) {}

  // ---- blocking setup (worker thread, before the control loop) ----
  // Returns "" on success, otherwise the reason. Never moves a motor.
  std::string check_config() {
    for (size_t i = 0; i < joints; ++i) {
      if (j_[i].skip)
        continue;
      std::vector<uint8_t> c;
      if (!request(j_[i].addr, 0x47, {}, c))
        return "J" + std::to_string(i + 1) + ": no reply to config read 0x47";
      std::string bad;
      if (c[mks::cfg_mode] != mks::mode_sr_close && c[mks::cfg_mode] != mks::mode_sr_vfoc)
        bad += " Mode must be SR_CLOSE(4) or SR_vFOC(5);";
      const int units = mks::units_per_rpm(c[mks::cfg_mstep]);
      if (!units) {
        bad += " MStep must be 16, 32, 64 or 128;";
      } else {
        units_[i] = uint16_t(units);
        // MStep put back from 128 to 16 with HmSpeed still x8 would home 8 times too fast
        const int hm_rpm = (c[mks::cfg_hmspeed] << 8 | c[mks::cfg_hmspeed + 1]) / units;
        if (hm_rpm > j_[i].max_rpm)
          bad += " HmSpeed " + std::to_string(hm_rpm) + " rpm is above max_rpm " + std::to_string(j_[i].max_rpm) + ";";
      }
      if (c[mks::cfg_respond] != 1 || c[mks::cfg_active] != 0)
        bad += " need Respond=on, Active=off (late reports would collide on the bus);";
      if (c[mks::cfg_hmmode] != 0)
        bad += " Hm_Mode must be limit sw;";
      if (c[mks::cfg_hmtrig] != 1) // switches wired NC (COM->IN_1, NC->EGND): pressed = open = High
        bad += " HmTrig must be High (NC switch);";
      if (c[mks::cfg_endlimit] != 0)
        bad += " EndLimit must be off (manual: on releases the shaft after homing);";
      if (!bad.empty())
        return "J" + std::to_string(i + 1) + ":" + bad;
    }
    return "";
  }

  // 0x91 go-home on each joint in `order` (0-based), then back off `backoff_rad` from the switch
  // and stay there (Annin-like). Fills sign(): the configured one (cross-checked when the motion
  // is clean), else the one measured from the approach direction.
  static constexpr double backoff_rad = 3.0 * M_PI / 180;
  std::string home(const std::vector<size_t> &order, const std::function<bool()> &keep_going,
                   const std::function<void(const std::string &)> &log) {
    const double quarter = mks::counts_per_rev / 4.0;
    for (size_t i : order) {
      const auto &j = j_[i];
      const std::string n = "J" + std::to_string(i + 1);
      std::vector<uint8_t> r;
      // Manual 5.4: on a closed switch the driver first backs off, then homes. That reversal
      // spoils a measured direction, so it is only allowed when the sign is configured.
      if (!request(j.addr, 0x34, {}, r))
        return halt(n + ": no reply to IO read 0x34");
      const bool on_switch = r[0] & 1; // IN_1 high = switch open = active (NC, HmTrig High; bench-verified)
      if (on_switch && !j.sign)
        return halt(n + " starts ON its switch and its sign is not configured: move it off first (GUI Rel)");
      log(n + ": go home (0x91)" + (on_switch ? ", starting on the switch: driver backs off first" : ""));
      if (!request(j.addr, 0x91, {}, r) || r[0] != 1)
        return halt(n + ": go home refused or no reply");
      int64_t last = 0;
      if (!read_axis(j.addr, last))
        return halt(n + ": no encoder reply");
      double fwd = 0, back = 0; // counts moved towards + / - (servo settling makes small reversals)
      uint32_t start = t_.now(), still_since = t_.now();
      // Evidence of the switch: IN_1 rising during this homing (a start on the switch does not
      // count), or the driver's reset of the axis to 0 after it was away from 0.
      bool moved = false, open_seen = !on_switch, switch_seen = false, in1 = on_switch;
      bool left_zero = std::llabs(last) >= 64;
      for (;;) {
        if (!keep_going())
          return halt(n + ": homing cancelled");
        if (uint32_t(t_.now() - start) > j.home_timeout_ms)
          return halt(n + ": homing timeout (switch not reached?)");
        t_.wait(20);
        int64_t c;
        if (!read_axis(j.addr, c))
          return halt(n + ": encoder lost while homing");
        std::vector<uint8_t> io; // bench J3: stops on the edge of its switch, which may open again
        if (request(j.addr, 0x34, {}, io)) {
          in1 = io[0] & 1;
          open_seen |= !in1;
          switch_seen |= in1 && open_seen;
        }
        const int64_t d = c - last;
        last = c;
        if (std::llabs(c) >= 64)
          left_zero = true;
        if (std::llabs(d) > 4) {
          moved = true;
          still_since = t_.now();
          if (std::llabs(c) >= 64) // landing on 0 is the driver's reset at the switch, not motion
            (d > 0 ? fwd : back) += double(std::llabs(d));
        } else if (!moved && uint32_t(t_.now() - start) > 1500) {
          return halt(n + ": no motion after go home (driver not in SR_CLOSE/SR_vFOC / disabled?)");
        } else if (moved && uint32_t(t_.now() - still_since) > 600) {
          // Stopped. Only a stop at the switch resets the axis to 0; anything else is a
          // stall (hard stop, missing switch on IN_1, overload) - never keep pushing.
          if (std::llabs(c) >= 64) {
            // Bench 2026-11-11 (J1, J3): the driver stops on the switch and zeroes the axis
            // later than 600 ms. Wait for that while there is evidence of the switch, or after a
            // long run (robot 2026-11-30 J3, J1: stopped on the switch, IN_1 never read high, zeroed late).
            if ((switch_seen || in1 || fwd + back >= quarter) && uint32_t(t_.now() - still_since) <= 3600)
              continue;
            return halt(n + ": stopped before the axis was zeroed (axis " + std::to_string(c) +
                        (switch_seen || in1 ? ", switch seen but no zero" : ", switch never seen on IN_1") +
                        "); stall?");
          }
          if (!switch_seen && !left_zero)
            return halt(n + ": stopped near axis 0 without the switch (IN_1 never rose, axis never left 0)");
          break; // stopped at the switch with the axis reset to 0
        }
      }
      // Bench 2026-11-11 (J1): a few counts back while stopping on the switch. A real reversal
      // (e.g. the driver backing off a closed switch) is far larger.
      if (!on_switch && std::min(fwd, back) > quarter)
        return halt(n + ": direction changed while homing (+" + std::to_string(int64_t(fwd)) + " / -" +
                    std::to_string(int64_t(back)) + " counts)");
      const bool measurable = !on_switch && fwd + back >= quarter;
      if (!j.sign && !measurable)
        return halt(n + ": homing ended after too little travel to measure the direction "
                        "(move it further from the switch, or configure its sign)");
      // Reachable axis values lie opposite the approach; joint - home has sign -sign(home).
      const int hs = j.home_rad < 0 ? -1 : 1, measured = hs * (fwd > back ? 1 : -1);
      if (j.sign && measurable && j.sign != measured)
        return halt(n + ": configured sign " + std::to_string(j.sign) +
                    " != measured " + std::to_string(measured));
      sign_[i] = j.sign ? j.sign : measured;
      const int approach = hs * sign_[i];
      const int32_t off = int32_t(std::lround(-approach * backoff_rad * j.counts_per_rad()));
      log(n + ": at switch (moved +" + std::to_string(int64_t(fwd)) + " / -" + std::to_string(int64_t(back)) +
          "); approach " + std::to_string(approach) + ", sign " + std::to_string(sign_[i]) +
          (j.sign ? " (configured)" : " (measured)") + ", backing off 3 deg (axis " + std::to_string(off) + ")");
      // Robot 2026-11-12 (J5, homed from on its switch): F5 refused (status 0) for > 1 s after the
      // axis settled at 0 - the driver had not finished its homing. Wait for 0xF1 = 1 (motor stop).
      for (uint32_t t0 = t_.now(), last_st = 0;;) {
        if (!keep_going())
          return halt(n + ": cancelled while waiting for the driver to finish homing");
        if (!request(j.addr, 0xF1, {}, r))
          return halt(n + ": no reply to status read 0xF1");
        if (r[0] == 1)
          break;
        if (r[0] != last_st)
          log(n + ": driver status " + std::to_string(r[0]) + " (5 = homing), waiting for 1 (stopped)");
        last_st = r[0];
        // Robot 2026-11-12 (J5, HmSpeed 60): status 3 (slowing down) for > 9 s after the zero, then
        // stopped at axis 0 on its own. Give the driver 30 s; it is only being polled, not commanded.
        if (uint32_t(t_.now() - t0) > 30000)
          return halt(n + ": driver not stopped 30 s after the zero (0xF1 = " + std::to_string(r[0]) + ")");
        t_.wait(50);
      }
      std::string why = "no reply";
      for (int k = 0; k < 10; ++k, t_.wait(100)) {
        if (!request(j.addr, 0xF5, f5(i, uint16_t(j.zero_rpm * units_[i]), off), r))
          why = "no reply";
        else if (r[0] == 1)
          break;
        else
          why = "status " + std::to_string(r[0]);
        if (k == 9)
          return halt(n + ": back-off refused (" + why + ", 10 tries)");
        log(n + ": back-off not accepted (" + why + "), retrying");
      }
      start = still_since = t_.now();
      if (!read_axis(j.addr, last))
        return halt(n + ": encoder lost while backing off");
      for (;;) {
        if (!keep_going())
          return halt(n + ": cancelled while backing off");
        const double turns = std::abs(double(off)) / mks::counts_per_rev;
        if (uint32_t(t_.now() - start) > 3000 + uint32_t(turns * 60000.0 / std::max<uint16_t>(j.zero_rpm, 1) * 1.5))
          return halt(n + ": back-off timeout");
        t_.wait(20);
        int64_t c;
        if (!read_axis(j.addr, c))
          return halt(n + ": encoder lost while backing off");
        if (std::llabs(c - off) <= 16)
          break;
        if (std::llabs(c - last) > 4)
          still_since = t_.now();
        else if (uint32_t(t_.now() - still_since) > 600) {
          // Robot 2026-11-12 (J2, gravity): the servo settles ~50 counts short of the target.
          if (std::llabs(c - off) <= mks::counts_per_rev / 64)
            break;
          return halt(n + ": stalled while backing off (axis " + std::to_string(c) + ", target " +
                      std::to_string(off) + ")");
        }
        last = c;
      }
      target_[i] = sent_[i] = off;
      cmd_[i] = double(off);
    }
    for (size_t i = 0; i < joints; ++i)
      if (j_[i].skip) { // shortcut: skipped joint mirrors its command (no motor); remove once it is wired
        sign_[i] = 1;
        target_[i] = sent_[i] = std::lround(-j_[i].home_rad * j_[i].counts_per_rad()); // joint 0
        cmd_[i] = double(target_[i]);
        samples_[i] = {cmd_[i], t_.now(), 0, true};
      }
    if (pipelined_) { // Respond off only now: the switch and back-off steps above need replies
      const std::string why = respond_off();
      if (!why.empty())
        return why;
    }
    homed_ = true;
    return "";
  }
  int sign(size_t i) const { return sign_[i]; }
  double target(size_t i) const { return cmd_[i]; } // latest commanded axis (no lead)
  bool homed() const { return homed_; }
  // stream: pipelined. After homing the drivers get Respond off (0x8C), so setpoints and stops are
  // written without waiting for a reply. Homing keeps Respond on. Not yet run on the robot.
  void set_pipelined(bool on) { pipelined_ = on; }

  // ---- Bus (control loop, non-blocking) ----
  bool verified() const override { return homed_; }
  Sample sample(size_t i) const override { return samples_[i]; }
  // Slowest streamed reply to a first attempt (exact below stream_timeout_ms: sizes it), and slowest
  // answer counted from the first attempt incl. retries (a reply later than the timeout is matched to the retry).
  uint32_t worst_reply_ms() const { return worst_reply_ms_; }
  uint32_t worst_wait_ms() const { return worst_wait_ms_; }
  uint32_t misses(size_t i) const { return misses_[i]; } // replies lost (timeouts) since start: bus health
  bool command(const std::array<double, joints> &target, const std::array<double, joints> &velocity) override {
    if (dead_ || !homed_)
      return false;
    for (size_t i = 0; i < joints; ++i)
      if (!std::isfinite(target[i]) || std::abs(target[i]) > 2e9 || !std::isfinite(velocity[i]))
        return false;
    const uint32_t now = t_.now(), dt = now - v_at_;
    v_at_ = now;
    for (size_t i = 0; i < joints; ++i) {
      // F5 brakes to stop at its target. A target the motor reaches before its next F5 (one per axis
      // per ~33-67 ms) makes it stop and restart every bus round (robot 2026-11-13: one GUI F5 ran
      // smooth, the MoveIt stream shook; the old v^2/2A lead + 20 % overspeed got there early).
      // So: target = command + v * lead_s (never reached while moving), speed = v plus a position
      // correction (command - encoder) / close_s. v is the trajectory's own speed (JTC velocity
      // command): a speed estimated from past commands lagged ~33 ms and every stop overshot
      // 0.11-0.18 deg and came back (robot 2026-12-09). Holding (v = 0) drops the lead at once.
      const double v = velocity[i]; // counts/s
      // Trajectory acceleration from consecutive JTC velocities (smooth spline samples). Without it a
      // decelerating joint runs ahead: each F5 speed is held until the next F5 to that axis and old
      // samples are predicted at today's lower speed (sim: 0.05 deg past the end of every stop).
      // Holding (v = 0, also a cancel's sudden hold) uses none: the speed jump is not an acceleration.
      const double a = v != 0 && dt >= 5 && dt <= 200 ? (v - v_[i]) / (dt * 0.001) : 0.0;
      v_[i] = v;
      cmd_[i] = target[i];
      const double cap = 0.35 * j_[i].counts_per_rad(); // shortcut: lead capped at 20 deg joint
      double lead = v * lead_s;
      double close_s = v == 0 ? correct_s : cruise_s;
      // Decelerating: never lead past where the trajectory stops (v^2 / 2|a|). Robot 2026-12-09: in the
      // last ~0.3 s of a stop the lead reached past the end; the joint ran ~0.1 deg beyond it and back.
      if (a * v < 0) {
        lead = std::copysign(std::min(std::abs(lead), v * v / (2 * std::abs(a))), v);
        close_s = std::clamp(std::abs(v / a), correct_s, cruise_s); // time left to the stop
      }
      target_[i] = std::lround(target[i] + std::clamp(lead, -cap, cap));
      // encoder samples are up to ~70 ms old while streaming: predict them to now at the mean commanded
      // speed since the sample. Sample stamps are on the tick() clock (Bridge device time), not t_.now().
      const auto &s = samples_[i];
      const double age = uint32_t(tick_now_ - s.stamp) * 0.001;
      const double enc = s.valid ? s.encoder + (v - a * age / 2) * age : cmd_[i];
      // F5 always drives towards target_: only the speed component in that direction counts
      // (a motor ahead of the command slows down instead of speeding up). Speed aimed at the middle of
      // the time this F5 is held.
      const double speed = (v + a * hold_s + (cmd_[i] - enc) / close_s) * (target_[i] >= enc ? 1 : -1);
      const double rpm = std::max(speed, 0.0) * 60.0 / mks::counts_per_rev;
      speed_[i] = mks::choose_speed(rpm * units_[i],
                                    uint16_t(std::min(j_[i].max_rpm * units_[i], 3000))); // 3000: top of the F5 field
    }
    stop_requested_ = false;
    stopping_ = false;
    return true;
  }
  void stop() override {
    stop_requested_ = true;
    stop_sent_.fill(false);
    still_.fill(0);
    v_.fill(0); // a re-arm starts without the old motion's speed
  }
  bool stopped() const override {
    if (!stopping_ && !stop_requested_)
      return false;
    for (size_t i = 0; i < joints; ++i)
      if (!stop_sent_[i] || still_[i] < 2 || !samples_[i].valid)
        return false;
    return true;
  }
  void tick(uint32_t now) override {
    tick_now_ = now;
    uint8_t b[256];
    for (size_t n; (n = t_.read(b, sizeof b)) > 0;)
      parser_.feed(b, n);
    if (busy_) {
      std::vector<uint8_t> d;
      if (parser_.take(j_[axis_].addr, code_, d)) {
        busy_ = false;
        if (!retries_)
          worst_reply_ms_ = std::max(worst_reply_ms_, uint32_t(now - sent_at_));
        worst_wait_ms_ = std::max(worst_wait_ms_, uint32_t(now - first_sent_at_));
        retries_ = 0;
        finish(d, now);
      } else if (uint32_t(now - sent_at_) >= stream_timeout_ms) {
        busy_ = false;
        ++misses_[axis_];
        // A lost frame is normal on a noisy bus: retry while the last sample is still fresh enough for the
        // Bridge, then skip this axis for one round; a driver that stays silent goes stale and is marked.
        auto &s = samples_[axis_];
        const uint32_t age = uint32_t(now - s.stamp);
        if (++retries_ >= stream_attempts || age >= stale_ms) {
          if (age > stale_ms) {
            s.valid = false;
            if (!s.fault) // keep a latched invalid/following fault: a later reply must not clear it
              s.fault = uint16_t(Fault::driver);
          }
          advance();
        }
      }
      return;
    }
    if (!homed_)
      return;
    if (pipelined_) {
      tick_pipelined(now);
      return;
    }
    const auto &j = j_[axis_];
    if (j.skip) {
      samples_[axis_] = {cmd_[axis_], now, 0, true};
      stop_sent_[axis_] = true;
      still_[axis_] = 2;
      advance();
      return;
    }
    if (step_ == 0 && stop_requested_ && !stop_sent_[axis_])
      send(mks::abs_axis(j.addr, 0, 0, 0), 0xF5, now); // speed 0, acc 0: immediate stop
    // also resend a changed speed: a hold keeps the target, but the speed computed from a sample taken
    // while still moving is too slow to close the gap (J5/J6 crawled at 1-3 rpm in the fake)
    else if (step_ == 0 && !stop_requested_ &&
             (target_[axis_] != sent_[axis_] || speed_[axis_] != sent_speed_[axis_])) {
      in_flight_ = target_[axis_]; // command() may change target_ before the reply
      send(f5(axis_, speed_[axis_], in_flight_), 0xF5, now);
    }
    else if (step_ == 1 && !stop_requested_ && !stopping_ && samples_[axis_].valid &&
             uint32_t(now - samples_[axis_].stamp) < read_every_ms) {
      // Setpoint just sent and the encoder is recent: skip the read so every axis gets F5 more often
      // (robot 2026-11-12: one F5 per axis per 33-50 ms looked jerky). Idle axes are read every round.
      advance();
    }
    else {
      step_ = 1;
      send(mks::frame(j.addr, 0x31), 0x31, now);
    }
  }

private:
  std::vector<uint8_t> f5(size_t i, uint16_t speed, int64_t axis) const { // speed in the driver's own units
    return mks::abs_axis(j_[i].addr, speed, mks::scale_acc(j_[i].acc, units_[i]), int32_t(axis));
  }
  std::string halt(const std::string &why) {
    for (const auto &j : j_) { // best effort: immediate stop on every axis
      if (j.skip)
        continue;
      std::vector<uint8_t> r;
      request(j.addr, 0xF5, mks::abs_axis(j.addr, 0, 0, 0), r);
    }
    return why;
  }
  bool request(uint8_t addr, uint8_t code, const std::vector<uint8_t> &frame_or_empty,
               std::vector<uint8_t> &reply) {
    const auto f = frame_or_empty.empty() ? mks::frame(addr, code) : frame_or_empty;
    for (int attempt = 0; attempt < 2; ++attempt) {
      parser_.clear();
      if (!t_.write(f)) {
        dead_ = true;
        return false;
      }
      const uint32_t start = t_.now();
      while (uint32_t(t_.now() - start) < reply_timeout_ms * 2) {
        uint8_t b[256];
        for (size_t n; (n = t_.read(b, sizeof b)) > 0;)
          parser_.feed(b, n);
        if (parser_.take(addr, code, reply))
          return true;
        t_.wait(1);
      }
    }
    return false;
  }
  bool read_axis(uint8_t addr, int64_t &counts) {
    std::vector<uint8_t> r;
    if (!request(addr, 0x31, {}, r))
      return false;
    counts = mks::int48(r.data());
    return true;
  }
  void send(const std::vector<uint8_t> &f, uint8_t code, uint32_t now) {
    if (!t_.write(f)) {
      dead_ = true;
      return;
    }
    code_ = code;
    pending_frame_ = f;
    sent_at_ = now;
    if (!retries_)
      first_sent_at_ = now;
    busy_ = true;
  }
  void finish(const std::vector<uint8_t> &d, uint32_t now) {
    if (code_ == 0xF5) {
      const bool stop = pending_frame_[3] == 0 && pending_frame_[4] == 0;
      if (d[0] == 0) { // run/stop refused: latched (only a timeout miss is transient)
        samples_[axis_].fault = uint16_t(Fault::invalid);
        samples_[axis_].valid = false;
      } else if (stop) {
        stop_sent_[axis_] = true;
        stopping_ = true;
      } else {
        sent_[axis_] = in_flight_;
        sent_speed_[axis_] = uint16_t(pending_frame_[3] << 8 | pending_frame_[4]);
      }
      step_ = 1;
      return;
    }
    const double c = double(mks::int48(d.data()));
    const uint32_t us = t_.now_us(); // when this reply was read: the velocity uses these (ms stamps are coarse)
    auto &s = samples_[axis_];
    still_[axis_] = s.valid && std::abs(c - s.encoder) <= 4 ? still_[axis_] + 1 : 0;
    const auto &j = j_[axis_];
    if (homed_ && !stop_requested_ && !stopping_ && j.follow_rad > 0 && s.fault != uint16_t(Fault::invalid) &&
        std::abs(c - cmd_[axis_]) > j.follow_rad * j.counts_per_rad())
      s.fault = uint16_t(Fault::following); // latched; Bridge then sees !measured and stops all
    if (s.fault == uint16_t(Fault::following)) { // keep reading so the stop can be confirmed
      s.encoder = c, s.stamp = now, s.stamp_us = us, s.valid = true;
    } else if (s.fault == 0 || s.fault == uint16_t(Fault::driver)) { // a reply clears a transient miss
      s = {c, now, 0, true, us};
    }
    advance();
  }
  // 0x8C respon=0 active=0 on every joint, read back with 0x47. The replies here are still on.
  std::string respond_off() {
    for (size_t i = 0; i < joints; ++i) {
      if (j_[i].skip)
        continue;
      const std::string n = "J" + std::to_string(i + 1);
      std::vector<uint8_t> r, c;
      if (!request(j_[i].addr, 0x8C, mks::frame(j_[i].addr, 0x8C, {0x00, 0x00}), r) || r[0] != 1)
        return n + ": Respond off (0x8C) refused or no reply";
      if (!request(j_[i].addr, 0x47, {}, c) || c[mks::cfg_respond] != 0)
        return n + ": Respond still on after 0x8C (0x47 read back)";
    }
    return "";
  }
  // stream: pipelined. Each changed setpoint or stop is written at once (no reply, Respond off); then one
  // encoder read, round robin. That read's reply is awaited, so nothing else is written while it is on the wire.
  void tick_pipelined(uint32_t now) {
    for (size_t i = 0; i < joints; ++i) {
      const auto &j = j_[i];
      if (j.skip)
        continue;
      if (stop_requested_) {
        if (!stop_sent_[i]) {
          if (!t_.write(mks::abs_axis(j.addr, 0, 0, 0))) {
            dead_ = true;
            return;
          }
          stop_sent_[i] = true;
          stopping_ = true;
          sent_speed_[i] = 0; // speed_ is >= 1, so the first setpoint after a stop is always sent
        }
      } else if (target_[i] != sent_[i] || speed_[i] != sent_speed_[i]) {
        if (!t_.write(f5(i, speed_[i], target_[i]))) {
          dead_ = true;
          return;
        }
        sent_[i] = target_[i];
        sent_speed_[i] = speed_[i];
      }
    }
    const auto &j = j_[axis_];
    if (j.skip) { // as in the serial path: no motor, mirrors its command
      samples_[axis_] = {cmd_[axis_], now, 0, true};
      stop_sent_[axis_] = true;
      still_[axis_] = 2;
      advance();
      return;
    }
    step_ = 1;
    send(mks::frame(j.addr, 0x31), 0x31, now);
  }
  void advance() {
    step_ = 0;
    retries_ = 0;
    axis_ = (axis_ + 1) % joints;
  }

  Transport &t_;
  std::array<MksJoint, joints> j_;
  mks::Parser parser_;
  std::array<Sample, joints> samples_{};
  std::array<uint32_t, joints> misses_{};
  uint32_t worst_reply_ms_{0}, worst_wait_ms_{0};
  std::array<int64_t, joints> target_{}, sent_{}; // target_: F5 target incl. lead
  std::array<double, joints> cmd_{};                // latest commanded axis, no lead
  std::array<double, joints> v_{};                  // latest commanded axis speed, for the acceleration
  uint32_t v_at_{0};                                // t_.now() of that command
  int64_t in_flight_{0};
  std::array<uint16_t, joints> units_{1, 1, 1, 1, 1, 1}; // per motor rpm, from each driver's MStep (check_config)
  std::array<uint16_t, joints> speed_{}, sent_speed_{};  // F5 speeds in those units
  std::array<int, joints> sign_{};
  std::array<bool, joints> stop_sent_{};
  std::array<unsigned, joints> still_{};
  std::vector<uint8_t> pending_frame_;
  size_t axis_{0};
  int step_{0};
  unsigned retries_{0};
  uint8_t code_{0};
  uint32_t sent_at_{0}, first_sent_at_{0}, tick_now_{0};
  bool busy_{false}, homed_{false}, dead_{false}, stop_requested_{false}, stopping_{false};
  bool pipelined_{false};
};
} // namespace ar4
