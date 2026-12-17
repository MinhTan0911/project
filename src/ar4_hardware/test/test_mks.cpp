// MKS codec + MksBus against simulated drivers on virtual time (no serial, no hardware).
#include "ar4_hardware/mks_bus.hpp"
#include <gtest/gtest.h>
#include <deque>
#include <map>
#include <set>

using namespace ar4;
using Bytes = std::vector<uint8_t>;

TEST(MksCodec, ManualExamples) {
  // Manual V1.0.6 §6.9 (position mode 4) and its stop examples.
  EXPECT_EQ(mks::abs_axis(1, 600, 2, 0x4000),
            (Bytes{0xFA, 0x01, 0xF5, 0x02, 0x58, 0x02, 0x00, 0x00, 0x40, 0x00, 0x8C}));
  EXPECT_EQ(mks::abs_axis(1, 600, 2, -0x4000),
            (Bytes{0xFA, 0x01, 0xF5, 0x02, 0x58, 0x02, 0xFF, 0xFF, 0xC0, 0x00, 0x0A}));
  EXPECT_EQ(mks::abs_axis(1, 0, 4, 0),
            (Bytes{0xFA, 0x01, 0xF5, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0xF4}));
  EXPECT_EQ(mks::abs_axis(1, 0, 0, 0),
            (Bytes{0xFA, 0x01, 0xF5, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0}));
  const uint8_t neg[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00};
  EXPECT_EQ(mks::int48(neg), -0x4000);
}

TEST(MksCodec, ParserSkipsNoiseAndOtherFrames) {
  mks::Parser p;
  Bytes rx{0x00, 0xFB, 0x02, 0x31, 1, 2, 3, 4, 5, 6, 0x00 /*bad chk*/};
  auto good = mks::frame(3, 0x31, {0, 0, 0, 0, 0x40, 0x00});
  good[0] = 0xFB;
  good.back() = mks::checksum(good.data(), good.size() - 1);
  rx.insert(rx.end(), good.begin(), good.end());
  p.feed(rx.data(), rx.size());
  Bytes d;
  EXPECT_FALSE(p.take(2, 0x31, d));
  ASSERT_TRUE(p.take(3, 0x31, d));
  EXPECT_EQ(mks::int48(d.data()), 0x4000);
}

namespace {
struct FakeAxis {
  double pos{12345}, target{12345}, rpm{0}, start{0};
  double switch_at{0}; // raw axis value of the homing switch
  int approach{-1};    // axis direction towards the switch
  double hm_rpm{60};
  bool homing{false}, backing{false}, has_switch{true}, silent{false}, refuse{false}, stuck{false};
  double hard_stop{1e18}; // |axis offset from start| where the mechanism blocks homing
  double overshoot{0};    // counts past the switch before settling back onto it
  double wrong_way{0};    // go home first drives this far away from the switch (miswired/misread IN_1)
  uint32_t busy_ms{0}, zeroed_at{0};    // F5 refused this long after the homing zero
  double sag{0};          // a loaded joint settles this many counts below its F5 target
  int drop{0};            // next replies lost on the bus (transient noise)
  bool in1_blind{false};  // 0x34 misses the switch while homing (pressed shorter than a poll)
  uint32_t zero_delay_ms{0}, at_switch_ms{0}; // driver zeroes the axis this long after stopping on the switch
  Bytes config = Bytes(mks::config_len, 0);
  bool releases{false}; // switch opens again shortly after the stop (joint resting on its edge)
  double wobble{0};     // the encoder reads up to +- this many counts off, 3 Hz (vFOC wobble, encoder nonlinearity)
  bool on_switch() const {
    return has_switch && (pos - switch_at) * approach >= 0 && !(releases && at_switch_ms > 40);
  }
  FakeAxis() {
    config[mks::cfg_mode] = 5;
    config[mks::cfg_mstep] = 16;
    config[mks::cfg_respond] = 1;
    config[mks::cfg_hmtrig] = 1;
  }
};

class FakeDrivers final : public Transport {
public:
  std::array<FakeAxis, joints> ax;
  std::deque<uint8_t> rx;
  uint32_t t{1000};
  std::vector<Bytes> sent;

  bool write(const Bytes &f) override {
    sent.push_back(f);
    if (f.size() < 4 || f[0] != 0xFA || f[1] < 1 || f[1] > joints)
      return true;
    auto &a = ax[f[1] - 1];
    if (a.silent)
      return true;
    if (a.drop > 0) {
      --a.drop;
      return true;
    }
    const uint8_t code = f[2];
    Bytes data;
    if (code == 0x47) {
      data = a.config;
    } else if (code == 0x31) {
      const auto v = int64_t(std::llround(a.pos + a.wobble * std::sin(0.019 * t)));
      for (int i = 5; i >= 0; --i)
        data.push_back(uint8_t(v >> (8 * i)));
    } else if (code == 0xF1) { // 1 stop, 5 homing (also while the driver finishes after the zero)
      data = {uint8_t(a.homing || (a.zeroed_at && t - a.zeroed_at < a.busy_ms) ? 5 : 1)};
    } else if (code == 0x34) {
      data = {uint8_t(a.on_switch() && !(a.in1_blind && a.homing))};
    } else if (code == 0x91) {
      a.homing = true;
      a.backing = a.on_switch() || a.wrong_way > 0; // manual 5.4: back off a closed switch first
      a.start = a.pos;
      data = {1};
    } else if (code == 0xF5) {
      const int rpm = f[3] << 8 | f[4];
      const int32_t axis = int32_t(uint32_t(f[6]) << 24 | uint32_t(f[7]) << 16 | uint32_t(f[8]) << 8 | f[9]);
      if (a.refuse || (rpm && a.zeroed_at && t - a.zeroed_at < a.busy_ms)) {
        data = {0};
      } else {
        a.homing = false;
        if (rpm == 0)
          a.target = a.pos;
        else
          a.target = axis, a.rpm = a.config[mks::cfg_mstep] == 128 ? rpm / 8.0 : rpm; // manual 9.1
        data = {1};
      }
    } else if (code == 0x8C) { // respon / active: the reply to this write is still sent
      a.config[mks::cfg_respond] = f[3];
      a.config[mks::cfg_active] = f[4];
      data = {1};
    } else {
      return true;
    }
    if (code == 0xF5 && !a.config[mks::cfg_respond]) // Respond off: position commands get no reply
      return true;
    Bytes r{0xFB, f[1], code};
    r.insert(r.end(), data.begin(), data.end());
    r.push_back(mks::checksum(r.data(), r.size()));
    rx.insert(rx.end(), r.begin(), r.end());
    return true;
  }
  size_t read(uint8_t *p, size_t n) override {
    size_t k = 0;
    while (k < n && !rx.empty()) {
      p[k++] = rx.front();
      rx.pop_front();
    }
    return k;
  }
  uint32_t now() override { return t; }
  void wait(uint32_t ms) override { advance(ms); }
  void advance(uint32_t ms) {
    t += ms;
    const double dt = ms * 0.001;
    for (auto &a : ax) {
      if (a.homing && a.backing) {
        const double next = a.pos - a.approach * a.hm_rpm / 60.0 * mks::counts_per_rev * dt;
        if (std::abs(next - a.start) >= a.hard_stop)
          continue; // blocked while backing off
        a.pos = next;
        if ((a.pos - a.switch_at) * a.approach < -200 && std::abs(a.pos - a.start) >= a.wrong_way)
          a.backing = false;
        continue;
      }
      if (a.homing) {
        const double next = a.pos + a.approach * a.hm_rpm / 60.0 * mks::counts_per_rev * dt;
        if (std::abs(next - a.start) >= a.hard_stop) {
          continue; // blocked: motor stalls, axis does not change
        }
        if (a.at_switch_ms || (a.has_switch && (next - a.switch_at) * (a.pos - a.switch_at) <= 0)) {
          // stopped on the switch, after overshooting it on the first step
          a.pos = a.at_switch_ms ? a.switch_at : a.switch_at + a.approach * a.overshoot;
          if ((a.at_switch_ms += ms) < a.zero_delay_ms)
            continue;
          a.pos = a.target = 0; // MKS: axis = 0 at the home switch
          a.zeroed_at = t;
          a.homing = false;
        } else {
          a.pos = next;
        }
        continue;
      }
      if (a.stuck)
        continue; // blocked joint: F5 accepted, motor does not move
      const double goal = a.target - a.sag, step = a.rpm / 60.0 * mks::counts_per_rev * dt, e = goal - a.pos;
      a.pos = std::abs(e) <= step ? goal : a.pos + (e > 0 ? step : -step);
    }
  }
  size_t stops() const {
    size_t n = 0;
    for (const auto &f : sent)
      n += f.size() == 11 && f[2] == 0xF5 && f[3] == 0 && f[4] == 0;
    return n;
  }
};

// Upstream mk3 home angles, Annin ratios; mixed approach directions.
std::array<MksJoint, joints> joints_cfg() {
  const double home[] = {170, -42, -89, -180, -105, -180}, ratio[] = {76.8, 30, 19.2, 56, 9.837, 14};
  std::array<MksJoint, joints> j{};
  for (size_t i = 0; i < joints; ++i)
    j[i] = {uint8_t(i + 1), ratio[i], home[i] * M_PI / 180, 0, 600, 236, 120000, 300, 5 * M_PI / 180};
  return j;
}
FakeDrivers drivers() {
  FakeDrivers f;
  const int approach[] = {-1, 1, 1, -1, 1, -1};
  for (size_t i = 0; i < joints; ++i) {
    f.ax[i].approach = approach[i];
    f.ax[i].switch_at = f.ax[i].pos + approach[i] * 30000.0; // ~2 motor turns away
  }
  return f;
}
const std::vector<size_t> order{0, 1, 2, 3, 4, 5};
auto ok = [] { return true; };
auto quiet = [](const std::string &) {};
// Replies arrive `lat` ms after the request: the instant fake hides the bus round time
// (robot 2026-11-13: replies took up to 5-6 ms).
struct Delayed final : Transport {
  FakeDrivers &f;
  uint32_t lat;
  std::deque<std::pair<uint32_t, uint8_t>> q;
  Delayed(FakeDrivers &x, uint32_t l) : f(x), lat(l) {}
  bool write(const Bytes &b) override {
    f.write(b);
    for (; !f.rx.empty(); f.rx.pop_front())
      q.push_back({f.t + lat, f.rx.front()});
    return true;
  }
  size_t read(uint8_t *p, size_t n) override {
    size_t k = 0;
    for (; !q.empty() && q.front().first <= f.t && k < n; q.pop_front())
      p[k++] = q.front().second;
    return k;
  }
  uint32_t now() override { return f.t; }
  void wait(uint32_t ms) override { f.advance(ms); }
};
} // namespace

TEST(MksBus, ConfigPrecheckAcceptsSerialClosedLoopModesOnly) {
  // SR_CLOSE (4) and SR_vFOC (5) may be mixed (user 2026-12-15: J1 J2 J3 J5 CLOSE, J4 J6 vFOC).
  auto f = drivers();
  for (size_t i : {0, 1, 2, 4})
    f.ax[i].config[mks::cfg_mode] = 4;
  MksBus bus(f, joints_cfg());
  EXPECT_EQ(bus.check_config(), "");
  for (int mode : {0, 1, 2, 3}) { // pulse modes, and SR_OPEN: no encoder loop
    f.ax[2].config[mks::cfg_mode] = mode;
    const auto why = bus.check_config();
    EXPECT_NE(why.find("J3: Mode must be SR_CLOSE(4) or SR_vFOC(5)"), std::string::npos) << mode << ": " << why;
  }
}

TEST(MksCodec, ChooseSpeedRoundsToTheNearestUnit) {
  // Round, not ceil: 2.4 -> 2 (ceil gave 3). No memory of the last speed sent (no hysteresis).
  EXPECT_EQ(mks::choose_speed(2.4, 500), 2);
  EXPECT_EQ(mks::choose_speed(2.6, 500), 3);
  EXPECT_EQ(mks::choose_speed(0.2, 500), 1);  // never 0 while streaming (0 is the stop frame)
  EXPECT_EQ(mks::choose_speed(900, 500), 500); // capped at max_rpm
}

TEST(MksCodec, FinerSpeedUnitsKeepTheAccRamp) {
  EXPECT_EQ(mks::scale_acc(150, 1), 150);
  EXPECT_EQ(mks::scale_acc(150, 8), 243); // 106 ticks per rpm -> 13 per 1/8 rpm
  EXPECT_EQ(mks::scale_acc(255, 8), 255); // fastest ramp: must not wrap to 0, which means no ramp
  EXPECT_EQ(mks::scale_acc(0, 8), 0);
}

TEST(MksBus, ConfigPrecheckRejectsActiveReports) {
  auto f = drivers();
  f.ax[3].config[mks::cfg_active] = 1;
  f.ax[5].config[mks::cfg_hmtrig] = 0;
  MksBus bus(f, joints_cfg());
  const auto why = bus.check_config();
  EXPECT_NE(why.find("J4"), std::string::npos);
  EXPECT_NE(why.find("Active=off"), std::string::npos);
  f.ax[3].config[mks::cfg_active] = 0;
  const auto why6 = bus.check_config();
  EXPECT_NE(why6.find("J6: HmTrig must be High"), std::string::npos) << why6;
  EXPECT_TRUE(f.sent.size() <= 4 * joints); // reads only, no motion frames
  EXPECT_EQ(f.stops(), 0u);
}

TEST(MksBus, ConfigPrecheckRejectsAnUnknownMStepAndTooFastHoming) {
  auto f = drivers();
  MksBus bus(f, joints_cfg()); // max_rpm 600
  f.ax[2].config[mks::cfg_mstep] = 8; // manual 9.1: a speed of 1200 runs 2400 rpm
  auto why = bus.check_config();
  EXPECT_NE(why.find("J3: MStep must be 16, 32, 64 or 128"), std::string::npos) << why;
  f.ax[2].config[mks::cfg_mstep] = 16;
  // J1 homes at 180 rpm: HmSpeed 1440 at MStep 128. Forgotten after going back to 16, it would home at 1440 rpm.
  auto &c = f.ax[0].config;
  c[mks::cfg_hmspeed] = 1440 >> 8, c[mks::cfg_hmspeed + 1] = 1440 & 0xFF;
  c[mks::cfg_mstep] = 128;
  EXPECT_EQ(bus.check_config(), "");
  c[mks::cfg_mstep] = 16;
  why = bus.check_config();
  EXPECT_NE(why.find("J1: HmSpeed 1440 rpm is above max_rpm 600"), std::string::npos) << why;
}

TEST(MksBus, HomingMeasuresSignAndBacksOffTheSwitch) {
  auto f = drivers();
  const auto cfg = joints_cfg();
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.check_config(), "");
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  ASSERT_TRUE(bus.homed());
  for (size_t i = 0; i < joints; ++i) {
    const int approach = f.ax[i].approach;
    EXPECT_EQ(bus.sign(i), (cfg[i].home_rad < 0 ? -1 : 1) * approach) << i;
    // rests backoff_rad off the switch, on the side opposite the approach
    const double expect = -approach * MksBus::backoff_rad * cfg[i].counts_per_rad();
    EXPECT_NEAR(f.ax[i].pos, expect, 16.5) << i;
    // and the joint formula maps it 3 deg inside the switch angle
    const double q = cfg[i].home_rad + f.ax[i].pos / (bus.sign(i) * cfg[i].counts_per_rad());
    EXPECT_NEAR(std::abs(q), std::abs(cfg[i].home_rad) - MksBus::backoff_rad, 1e-3) << i;
  }
}

TEST(MksBus, ConfiguredSignMismatchAbortsAndStopsAll) {
  auto f = drivers();
  auto cfg = joints_cfg();
  cfg[1].sign = -(cfg[1].home_rad < 0 ? -1 : 1) * f.ax[1].approach; // wrong on purpose
  MksBus bus(f, cfg);
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J2: configured sign"), std::string::npos) << why;
  EXPECT_FALSE(bus.homed());
  EXPECT_GE(f.stops(), joints);
}

TEST(MksBus, MissingSwitchTimesOutAndStops) {
  auto f = drivers();
  f.ax[0].has_switch = false;
  auto cfg = joints_cfg();
  cfg[0].home_timeout_ms = 5000;
  MksBus bus(f, cfg);
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J1: homing timeout"), std::string::npos) << why;
  EXPECT_GE(f.stops(), joints);
  EXPECT_FALSE(bus.verified());
}

TEST(MksBus, HardStopBeforeSwitchHaltsQuickly) {
  auto f = drivers();
  f.ax[0].has_switch = false;
  f.ax[0].hard_stop = 10000; // blocked ~0.6 turn after starting
  MksBus bus(f, joints_cfg()); // home_timeout 120 s
  const uint32_t t0 = f.t;
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J1: stopped before the axis was zeroed"), std::string::npos) << why;
  EXPECT_LT(f.t - t0, 5000u); // seconds, not the 120 s timeout (incl. the 3.6 s late-zero wait after a long run)
  EXPECT_GE(f.stops(), joints);
}

TEST(MksBus, CancelDuringHomingStops) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  int calls = 0;
  const auto why = bus.home(order, [&] { return ++calls < 10; }, quiet);
  EXPECT_NE(why.find("cancelled"), std::string::npos) << why;
  EXPECT_GE(f.stops(), joints);
}

namespace {
void run(FakeDrivers &f, MksBus &bus, uint32_t ms) {
  for (uint32_t k = 0; k < ms; ++k) {
    bus.tick(f.t);
    f.advance(1);
  }
}
// JTC velocity command while streaming `counts` per 17 ms cycle (60 Hz); `still` = holding
std::array<double, joints> speed(double counts) {
  std::array<double, joints> v;
  v.fill(counts / 0.017);
  return v;
}
const std::array<double, joints> still{};
} // namespace

TEST(MksBus, StreamsSetpointsAndReadsAllAxes) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 30; ++cycle) { // 60 Hz, 0.5 s, +500 counts/cycle on every axis
    for (auto &v : tgt)
      v += 500;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    run(f, bus, 17);
  }
  for (int cycle = 0; cycle < 40; ++cycle) { // JTC keeps sending the final point: the lead decays to 0
    ASSERT_TRUE(bus.command(tgt, still));
    run(f, bus, 17);
  }
  for (size_t i = 0; i < joints; ++i) {
    const auto s = bus.sample(i);
    EXPECT_TRUE(s.valid) << i;
    EXPECT_EQ(s.fault, 0) << i;
    EXPECT_LT(uint32_t(f.t - s.stamp), 100u) << i; // fresh
    EXPECT_NEAR(f.ax[i].pos, tgt[i], 1.0) << i;
    EXPECT_NEAR(s.encoder, tgt[i], 1.0) << i;
  }
  for (const auto &fr : f.sent) // never above max_rpm
    if (fr.size() == 11 && fr[2] == 0xF5)
      EXPECT_LE(fr[3] << 8 | fr[4], 600);
}

TEST(MksBus, SilentDriverIsMarkedOthersStayValid) {
  for (uint32_t lat : {0u, 3u, 5u}) {
    auto f = drivers();
    Delayed d(f, lat);
    MksBus bus(d, joints_cfg());
    ASSERT_EQ(bus.home(order, ok, quiet), "");
    run(f, bus, 200);
    f.ax[2].silent = true;
    uint32_t worst = 0; // retries on the silent axis must not starve the others
    for (int k = 0; k < 300; ++k) {
      run(f, bus, 1);
      for (size_t i : {0, 1, 3, 4, 5})
        worst = std::max(worst, uint32_t(f.t - bus.sample(i).stamp));
    }
    EXPECT_FALSE(bus.sample(2).valid) << lat;
    EXPECT_EQ(bus.sample(2).fault, uint16_t(Fault::driver)) << lat;
    EXPECT_LE(worst, MksBus::stale_ms) << lat;
    for (size_t i : {0, 1, 3, 4, 5})
      EXPECT_TRUE(bus.sample(i).valid) << lat << " " << i;
  }
}

TEST(MksBus, LostRepliesKeepTheLastSampleWhileFresh) {
  // run 22/23: J4 (moving) / J2 (standing still) missed 2 replies in a row -> whole arm tripped
  for (uint32_t lat : {0u, 3u, 5u})
    for (bool stream : {false, true})
      for (int drop = 1; drop <= 6; ++drop) {
        auto f = drivers();
        Delayed d(f, lat);
        MksBus bus(d, joints_cfg());
        ASSERT_EQ(bus.home(order, ok, quiet), "");
        std::array<double, joints> tgt{};
        for (size_t i = 0; i < joints; ++i)
          tgt[i] = bus.target(i);
        uint32_t worst = 0; // oldest sample of any axis, as the Bridge sees it
        for (int k = 0; k < 600; ++k) {
          if (k % 17 == 0) {
            for (auto &q : tgt)
              q += stream ? 500 : 0;
            ASSERT_TRUE(bus.command(tgt, speed(stream ? 500 : 0)));
          }
          if (k == 200)
            f.ax[1].drop = drop;
          run(f, bus, 1);
          if (k < 150)
            continue;
          for (size_t i = 0; i < joints; ++i)
            worst = std::max(worst, uint32_t(f.t - bus.sample(i).stamp));
          const auto s = bus.sample(1);
          if (worst <= MksBus::stale_ms) {
            ASSERT_TRUE(s.valid) << lat << " " << stream << " " << drop << " " << k;
            ASSERT_EQ(s.fault, 0) << lat << " " << stream << " " << drop << " " << k;
          }
        }
        EXPECT_EQ(bus.misses(1), uint32_t(drop)); // every lost reply is counted
        EXPECT_LT(bus.worst_reply_ms(), MksBus::stream_timeout_ms); // a retried reply is not a slow reply
        if (drop <= 2) // the Bridge must not trip the arm on two lost replies
          EXPECT_LE(worst, MksBus::stale_ms) << lat << " " << stream << " " << drop;
        EXPECT_TRUE(bus.sample(1).valid) << drop; // recovers after the noise
        EXPECT_EQ(bus.misses(0), 0u);
      }
}

TEST(MksBus, RefusedSetpointLatchesFault) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  f.ax[4].refuse = true;
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos + 100;
  ASSERT_TRUE(bus.command(tgt, still));
  run(f, bus, 300);
  EXPECT_FALSE(bus.sample(4).valid);
  EXPECT_EQ(bus.sample(4).fault, uint16_t(Fault::invalid));
  f.ax[4].refuse = false;
  f.ax[4].drop = 10; // lost replies on the stale refused axis, then good ones
  run(f, bus, 500);
  EXPECT_FALSE(bus.sample(4).valid); // the refusal stays latched
  EXPECT_EQ(bus.sample(4).fault, uint16_t(Fault::invalid));
}

TEST(MksBus, RearmAfterStopStartsWithoutTheOldLead) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 30; ++cycle) {
    for (auto &v : tgt)
      v += 500;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    run(f, bus, 17);
  }
  bus.stop();
  run(f, bus, 120);
  std::array<double, joints> hold{};
  for (size_t i = 0; i < joints; ++i)
    hold[i] = bus.sample(i).encoder;
  const size_t from = f.sent.size();
  ASSERT_TRUE(bus.command(hold, still)); // re-arm at the measured position
  run(f, bus, 17);
  int64_t sent = INT64_MIN;
  for (size_t k = from; k < f.sent.size(); ++k) {
    const auto &fr = f.sent[k];
    if (fr.size() == 11 && fr[1] == 1 && fr[2] == 0xF5 && (fr[3] | fr[4]))
      sent = int32_t(uint32_t(fr[6]) << 24 | uint32_t(fr[7]) << 16 | uint32_t(fr[8]) << 8 | fr[9]);
  }
  ASSERT_NE(sent, INT64_MIN);
  EXPECT_NEAR(double(sent), hold[0], 1); // no lead from the motion before the stop
}

TEST(MksBus, CancelHoldIsNotTakenAsADeceleration) {
  // JTC cancel: the command jumps to an (older) measured position with velocity 0 while the joint still
  // runs. That speed jump is no deceleration: taken as one it would predict the encoder far ahead and
  // drive back hard.
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{}, hold{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 30; ++cycle) {
    for (auto &v : tgt)
      v += 500;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    if (cycle == 28)
      for (size_t i = 0; i < joints; ++i)
        hold[i] = bus.sample(i).encoder; // JTC state one cycle before the cancel
    run(f, bus, 17);
  }
  const size_t from = f.sent.size();
  ASSERT_TRUE(bus.command(hold, still));
  run(f, bus, 17);
  // correction only: back to the hold point at |hold - encoder| / correct_s, a few cycles of travel at most
  const int cap = int(std::ceil(3 * 500 / MksBus::correct_s * 60 / mks::counts_per_rev)) + 1;
  size_t n = 0;
  for (size_t k = from; k < f.sent.size(); ++k) {
    const auto &fr = f.sent[k];
    if (fr.size() == 11 && fr[2] == 0xF5 && (fr[3] | fr[4])) {
      const int32_t sent = int32_t(uint32_t(fr[6]) << 24 | uint32_t(fr[7]) << 16 | uint32_t(fr[8]) << 8 | fr[9]);
      EXPECT_NEAR(double(sent), hold[fr[1] - 1], 1) << int(fr[1]); // no lead
      EXPECT_LE(fr[3] << 8 | fr[4], cap) << int(fr[1]);
      ++n;
    }
  }
  EXPECT_GE(n, 3u);
}

TEST(MksBus, StopHoldsAndIsConfirmed) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos + 200000; // far away
  ASSERT_TRUE(bus.command(tgt, still));
  run(f, bus, 100);
  bus.stop();
  EXPECT_FALSE(bus.stopped());
  run(f, bus, 300);
  EXPECT_TRUE(bus.stopped());
  std::array<double, joints> held{};
  for (size_t i = 0; i < joints; ++i)
    held[i] = f.ax[i].pos;
  run(f, bus, 300);
  for (size_t i = 0; i < joints; ++i)
    EXPECT_EQ(f.ax[i].pos, held[i]) << i;
}

TEST(MksBus, FollowingErrorLatchesAndStopIsStillConfirmed) {
  auto f = drivers();
  const auto cfg = joints_cfg();
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  f.ax[2].stuck = true; // J3 blocked (collision)
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  const double limit = cfg[2].follow_rad * cfg[2].counts_per_rad();
  int cycles = 0;
  while (bus.sample(2).fault == 0 && cycles < 200) {
    for (auto &v : tgt)
      v += 300;
    ASSERT_TRUE(bus.command(tgt, speed(300)));
    run(f, bus, 17);
    ++cycles;
  }
  EXPECT_EQ(bus.sample(2).fault, uint16_t(Fault::following));
  EXPECT_LT(300.0 * cycles, limit + 300 * 4); // caught within a few cycles of crossing the limit
  for (size_t i : {0, 1, 3, 4, 5})
    EXPECT_EQ(bus.sample(i).fault, 0) << i; // healthy joints keep tracking without a false trip
  bus.stop(); // what Bridge does when a sample faults
  run(f, bus, 300);
  EXPECT_TRUE(bus.stopped());
  run(f, bus, 100);
  EXPECT_EQ(bus.sample(2).fault, uint16_t(Fault::following)); // latched
}

TEST(MksBus, SkippedJointIsNeverAddressedAndMirrorsCommands) {
  auto f = drivers();
  auto cfg = joints_cfg();
  cfg[5].skip = true;
  f.ax[5].config[mks::cfg_hmtrig] = 0; // J6 driver misconfigured: must not matter
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.check_config(), "");
  ASSERT_EQ(bus.home({0, 1, 2, 3, 4}, ok, quiet), "");
  const double zero6 = -cfg[5].home_rad * cfg[5].counts_per_rad();
  EXPECT_NEAR(bus.sample(5).encoder, zero6, 1);
  EXPECT_TRUE(bus.sample(5).valid);
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  tgt[5] = zero6 + 1000;
  ASSERT_TRUE(bus.command(tgt, still));
  run(f, bus, 200);
  EXPECT_NEAR(bus.sample(5).encoder, zero6 + 1000, 1);
  EXPECT_EQ(bus.sample(5).fault, 0);
  bus.stop();
  run(f, bus, 300);
  EXPECT_TRUE(bus.stopped());
  for (const auto &fr : f.sent)
    EXPECT_NE(fr[1], 6) << "frame sent to the skipped J6";
}

TEST(MksBus, StartingOnTheSwitchIsRefusedWithoutMotion) {
  auto f = drivers();
  f.ax[1].switch_at = f.ax[1].pos - f.ax[1].approach * 1000.0; // J2 already past its switch
  MksBus bus(f, joints_cfg());
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J2 starts ON its switch"), std::string::npos) << why;
  for (const auto &fr : f.sent)
    EXPECT_FALSE(fr[1] == 2 && fr[2] == 0x91) << "J2 must not be sent go-home";
}

TEST(MksBus, LateZeroOnTheSwitchIsAwaited) {
  auto f = drivers();
  f.ax[0].zero_delay_ms = 1500; // bench J1: zero comes well after the motor stops
  f.ax[0].overshoot = 40;       // ...after a small settle back onto the switch
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  EXPECT_EQ(bus.sign(0), f.ax[0].approach); // home_rad > 0
}

TEST(MksBus, SwitchThatOpensAgainBeforeTheLateZeroIsStillAwaited) {
  auto f = drivers();
  f.ax[2].zero_delay_ms = 1500; // bench J3: late zero, and IN_1 reads 0 again by then
  f.ax[2].releases = true;
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
}

// Bench signs (J1..J5 measured 2026-11-11) let the driver back off a closed switch, and let a
// joint that starts close to its switch home, like the Annin firmware.
std::array<MksJoint, joints> signed_cfg(const FakeDrivers &f) {
  auto cfg = joints_cfg();
  for (size_t i = 0; i < joints; ++i)
    cfg[i].sign = (cfg[i].home_rad < 0 ? -1 : 1) * f.ax[i].approach;
  return cfg;
}

TEST(MksBus, ConfiguredSignHomesFromOnTheSwitchAndFromCloseBy) {
  auto f = drivers();
  f.ax[1].switch_at = f.ax[1].pos - f.ax[1].approach * 1000.0; // J2 on its switch
  f.ax[4].switch_at = f.ax[4].pos + f.ax[4].approach * 1000.0; // J5 1000 counts before it
  const auto cfg = signed_cfg(f);
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  for (size_t i = 0; i < joints; ++i) {
    EXPECT_EQ(bus.sign(i), cfg[i].sign) << i;
    EXPECT_NEAR(f.ax[i].pos, -f.ax[i].approach * MksBus::backoff_rad * cfg[i].counts_per_rad(), 20) << i;
  }
}

TEST(MksBus, ConfiguredSignThatContradictsACleanHomingStops) {
  auto f = drivers();
  auto cfg = signed_cfg(f);
  cfg[3].sign = -cfg[3].sign; // J4 configured wrong
  MksBus bus(f, cfg);
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J4: configured sign"), std::string::npos) << why;
}

TEST(MksBus, UnsignedJointCloseToItsSwitchIsStillRefused) {
  auto f = drivers();
  f.ax[4].switch_at = f.ax[4].pos + f.ax[4].approach * 1000.0;
  MksBus bus(f, joints_cfg());
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J5: homing ended after too little travel"), std::string::npos) << why;
}

// Review 2026-11-12: a configured sign must not switch off the other homing checks.
TEST(MksBus, StopNearZeroWithoutTheSwitchHalts) {
  auto f = drivers();
  f.ax[0].pos = f.ax[0].target = 10; // axis already near 0 after power-up
  f.ax[0].has_switch = false;
  f.ax[0].hm_rpm = 6;      // ~33 counts per poll
  f.ax[0].hard_stop = 60;  // jammed before ever leaving +-64
  MksBus bus(f, signed_cfg(f));
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J1: stopped near axis 0 without the switch"), std::string::npos) << why;
  EXPECT_GE(f.stops(), joints);
}

TEST(MksBus, ConfiguredSignStillHaltsOnALargeReversal) {
  auto f = drivers();
  f.ax[1].wrong_way = 9000; // J2 not on its switch, but go home first drives away from it
  MksBus bus(f, signed_cfg(f));
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J2: direction changed"), std::string::npos) << why;
}

TEST(MksBus, StallAfterBackingOffAClosedSwitchHaltsQuickly) {
  auto f = drivers();
  f.ax[0].switch_at = f.ax[0].pos - f.ax[0].approach * 100.0; // J1 just on its switch
  f.ax[0].hm_rpm = 6;
  f.ax[0].hard_stop = 250; // jams off the switch while backing off
  MksBus bus(f, signed_cfg(f));
  const uint32_t t0 = f.t;
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J1: stopped before the axis was zeroed"), std::string::npos) << why;
  EXPECT_LT(f.t - t0, 2500u); // not the 3.6 s late-zero wait
}

TEST(MksBus, StallWhileBackingOffHalts) {
  auto f = drivers();
  f.ax[0].stuck = true; // homes, then cannot leave the switch
  MksBus bus(f, signed_cfg(f));
  const auto why = bus.home(order, ok, quiet);
  EXPECT_NE(why.find("J1: stalled while backing off"), std::string::npos) << why;
  EXPECT_GE(f.stops(), joints);
}

TEST(MksBus, ZeroFromAwayCountsAsTheSwitchEvenIfIn1IsMissed) {
  auto f = drivers();
  f.ax[2].in1_blind = true; // J3 switch pressed shorter than a poll
  MksBus bus(f, signed_cfg(f));
  ASSERT_EQ(bus.home(order, ok, quiet), "");
}

TEST(MksBus, LateZeroAfterALongRunIsAwaitedWithoutIn1) {
  auto f = drivers();
  f.ax[2].in1_blind = true;     // robot 2026-11-30 J3: IN_1 never read high while homing...
  f.ax[2].zero_delay_ms = 1500; // ...and the zero came after the 600 ms stop check
  MksBus bus(f, signed_cfg(f));
  ASSERT_EQ(bus.home(order, ok, quiet), "");
}

TEST(MksBus, StartOnTheSwitchAtAxisZeroStillHomes) {
  auto f = drivers();
  // J5 after an earlier homing: resting on its switch with the axis already at 0
  f.ax[4].pos = f.ax[4].target = 0;
  f.ax[4].switch_at = -f.ax[4].approach * 100.0;
  f.ax[4].in1_blind = true; // IN_1 reads 1 before go home; the edges while homing are missed
  MksBus bus(f, signed_cfg(f));
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  EXPECT_NEAR(f.ax[4].pos, -f.ax[4].approach * MksBus::backoff_rad * signed_cfg(f)[4].counts_per_rad(), 20);
}

TEST(MksBus, LoadedJointSettlingShortOfTheBackOffIsAccepted) {
  auto f = drivers();
  for (auto &a : f.ax)
    a.sag = 47; // robot J2: stopped at 4049 for a 4096 target
  MksBus bus(f, signed_cfg(f));
  ASSERT_EQ(bus.home(order, ok, quiet), "");
}

TEST(MksBus, BackOffWaitsUntilTheDriverHasFinishedHoming) {
  auto f = drivers();
  f.ax[4].busy_ms = 12000; // robot J5: still homing (status 5, then 3) > 9 s after the axis settled at 0
  MksBus bus(f, signed_cfg(f));
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  auto g = drivers();
  g.ax[3].busy_ms = 60000; // a driver that never finishes still halts
  MksBus bus2(g, signed_cfg(g));
  const auto why = bus2.home(order, ok, quiet);
  EXPECT_NE(why.find("J4: driver not stopped 30 s after the zero"), std::string::npos) << why;
}

TEST(MksBus, StreamedTargetLeadsByTheHorizon) {
  auto f = drivers();
  const auto cfg = joints_cfg();
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 30; ++cycle) { // constant 500 counts per 17 ms
    for (auto &v : tgt)
      v += 500;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    run(f, bus, 17);
  }
  // last F5 to J1: v = 500/0.017 -> lead v * lead_s
  int64_t sent = 0;
  for (const auto &fr : f.sent)
    if (fr.size() == 11 && fr[1] == 1 && fr[2] == 0xF5 && (fr[3] | fr[4]))
      sent = int32_t(uint32_t(fr[6]) << 24 | uint32_t(fr[7]) << 16 | uint32_t(fr[8]) << 8 | fr[9]);
  const double v = 500 / 0.017;
  EXPECT_NEAR(double(sent) - bus.target(0), v * MksBus::lead_s, 300);
  EXPECT_DOUBLE_EQ(bus.target(0), tgt[0]); // diagnostics/following use the command, not the lead
  for (size_t i = 0; i < joints; ++i)
    EXPECT_EQ(bus.sample(i).fault, 0) << i; // the lead is not a following error
}

TEST(MksBus, LeadIgnoresCommandSpeedNoise) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  std::vector<int64_t> leads; // F5 target - the command it was built from, J1, steady phase
  for (int cycle = 0; cycle < 60; ++cycle) { // mean 500 counts/17 ms, +-20 % alternating noise
    for (auto &v : tgt)
      v += cycle % 2 ? 400 : 600;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    const size_t from = f.sent.size();
    run(f, bus, 17);
    if (cycle >= 40)
      for (size_t k = from; k < f.sent.size(); ++k) {
        const auto &fr = f.sent[k];
        if (fr.size() == 11 && fr[1] == 1 && fr[2] == 0xF5)
          leads.push_back(int32_t(uint32_t(fr[6]) << 24 | uint32_t(fr[7]) << 16 | uint32_t(fr[8]) << 8 | fr[9]) -
                          int64_t(tgt[0]));
      }
  }
  ASSERT_GE(leads.size(), 10u);
  const auto [lo, hi] = std::minmax_element(leads.begin(), leads.end());
  // raw +-20 % speed noise would swing the v * lead_s lead by ~+-20 % (~1800 counts here)
  EXPECT_LT(*hi - *lo, 600) << *lo << ".." << *hi;
}

TEST(MksBus, SteadyStreamingNeverReachesTheTargetEarly) {
  // Robot 2026-11-13: one long F5 from the GUI ran smooth, the MoveIt stream shook. F5 stops at its
  // target, so a motor that reaches the streamed target before the next update stops and restarts.
  // tick() runs on the Bridge device clock, not the transport clock (System: now - start): offset it.
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  const double start = f.ax[0].pos;
  unsigned arrived = 0, ticks = 0;
  double from = 0;
  for (int cycle = 0; cycle < 60; ++cycle) { // constant 500 counts per 17 ms
    for (auto &v : tgt)
      v += 500;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    if (cycle == 20)
      from = f.ax[0].pos;
    for (int k = 0; k < 17; ++k) {
      bus.tick(f.t - 900);
      f.advance(1);
      if (cycle >= 20) {
        ++ticks;
        arrived += std::abs(f.ax[0].pos - f.ax[0].target) < 1;
      }
    }
  }
  EXPECT_EQ(arrived, 0u) << "J1 sat on its F5 target in " << arrived << "/" << ticks << " ms";
  const double speed = (f.ax[0].pos - from) / (ticks * 1e-3), want = 500 / 0.017;
  EXPECT_NEAR(speed, want, 0.05 * want); // runs at the trajectory speed, not faster
  EXPECT_NEAR(f.ax[0].pos - start, tgt[0] - start, 0.02 * (tgt[0] - start)); // and keeps up
}

TEST(MksBus, SmoothStopDoesNotOvershoot) {
  // MoveIt ramps the speed down; a lagging speed estimate would carry J1 past the end of the move.
  auto f = drivers();
  const auto cfg = joints_cfg();
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  auto step = [](int c) { return c < 30 ? 500.0 : std::max(0.0, 500.0 * (60 - c) / 30); };
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  double end = tgt[0], past = -1e9;
  for (int c = 0; c < 100; ++c)
    end += step(c);
  // 30 cycles at 500 counts/17 ms (~17 deg/s J1), ramp to 0 over 30 (~16 deg/s^2), hold 40
  for (int cycle = 0; cycle < 100; ++cycle) {
    for (auto &v : tgt)
      v += step(cycle);
    ASSERT_TRUE(bus.command(tgt, speed((step(cycle) + step(cycle + 1)) / 2))); // JTC: speed at this point
    for (int k = 0; k < 17; ++k) {
      bus.tick(f.t);
      f.advance(1);
      past = std::max(past, f.ax[0].pos - end);
    }
  }
  const double deg = M_PI / 180 * cfg[0].counts_per_rad();
  // Robot 2026-12-09: every stop went 0.11-0.18 deg past the end and back (a jerk through the gear
  // play) when the speed was estimated from the last 4 commands (~33 ms lag). With the JTC velocity: ~0.
  EXPECT_LT(past, 0.02 * deg) << past / deg << " deg past the end";
  EXPECT_NEAR(f.ax[0].pos, end, 1.0);
}

TEST(MksBus, DeceleratingTargetNeverPassesTheStop) {
  // Robot 2026-12-09: in the last ~0.3 s of a stop the lead (v * lead_s) reached past the end of the move
  // (lead > v^2 / 2a when v < lead_s * a); the joint ran towards it between two F5, ~0.1 deg past, and back.
  auto f = drivers();
  const auto cfg = joints_cfg();
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  auto step = [](int c) { return c < 30 ? 500.0 : std::max(0.0, 500.0 * (60 - c) / 30); };
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  double end = tgt[0], beyond = -1e9;
  for (int c = 0; c < 100; ++c)
    end += step(c);
  const size_t from = f.sent.size();
  for (int cycle = 0; cycle < 100; ++cycle) {
    for (auto &v : tgt)
      v += step(cycle);
    ASSERT_TRUE(bus.command(tgt, speed((step(cycle) + step(cycle + 1)) / 2)));
    run(f, bus, 17);
  }
  for (size_t k = from; k < f.sent.size(); ++k) {
    const auto &fr = f.sent[k];
    if (fr.size() == 11 && fr[1] == 1 && fr[2] == 0xF5 && (fr[3] | fr[4]))
      beyond = std::max(beyond, int32_t(uint32_t(fr[6]) << 24 | uint32_t(fr[7]) << 16 | uint32_t(fr[8]) << 8 | fr[9]) - end);
  }
  const double deg = M_PI / 180 * cfg[0].counts_per_rad();
  EXPECT_LT(beyond, 0.01 * deg) << beyond / deg << " deg: F5 target past the end of the move";
}

TEST(MksBus, CruiseHoldsTheSpeedWhileTheEncoderWobbles) {
  // Robot 2026-12-13: in the constant-speed part of a move the F5 rpm followed every small encoder error, so the
  // joint never ran at a steady speed. 36 counts = 0.8 deg motor, the wobble measured in SR_vFOC.
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i) {
    tgt[i] = f.ax[i].pos;
    f.ax[i].wobble = 36;
  }
  // ramp up 30 cycles, cruise at 140 counts/17 ms (30 rpm), ramp down 30, hold 20
  auto step = [](int c) { return 140.0 * std::clamp(std::min(c, 180 - c) / 30.0, 0.0, 1.0); };
  std::array<int, joints> lo, hi{};
  lo.fill(1000);
  for (int cycle = 0; cycle < 200; ++cycle) {
    for (auto &v : tgt)
      v += step(cycle);
    ASSERT_TRUE(bus.command(tgt, speed((step(cycle) + step(cycle + 1)) / 2)));
    const size_t from = f.sent.size();
    run(f, bus, 17);
    for (size_t k = from; cycle >= 45 && cycle < 145 && k < f.sent.size(); ++k)
      if (const auto &fr = f.sent[k]; fr.size() == 11 && fr[2] == 0xF5) {
        const size_t i = fr[1] - 1u;
        lo[i] = std::min(lo[i], fr[3] << 8 | fr[4]);
        hi[i] = std::max(hi[i], fr[3] << 8 | fr[4]);
      }
  }
  for (size_t i = 0; i < joints; ++i) {
    EXPECT_LE(hi[i] - lo[i], 1) << "J" << i + 1 << " cruised at " << lo[i] << ".." << hi[i] << " rpm"; // F5 rpm is an integer
    EXPECT_NEAR(f.ax[i].pos, tgt[i], 1.0) << i; // and the stop is still exact
  }
}

TEST(MksBus, MStep128HoldsASpeedBetweenTwoWholeRpm) {
  // Robot 2026-12-15: J6 planned at 5.56 rpm ran at 5 and 6 rpm in turns: at MStep 16 a driver takes whole rpm.
  // Manual 9.1: at MStep 128 a speed of 1200 runs 150 rpm, and the acc ramp is timed per speed unit.
  auto f = drivers();
  for (auto &a : f.ax)
    a.config[mks::cfg_mstep] = 128;
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.check_config(), "");
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::set<int> accs;
  auto speeds = [&](size_t from) {
    std::vector<int> v;
    for (size_t k = from; k < f.sent.size(); ++k)
      if (const auto &fr = f.sent[k]; fr.size() == 11 && fr[2] == 0xF5) {
        v.push_back(fr[3] << 8 | fr[4]);
        accs.insert(fr[5]);
      }
    return v;
  };
  EXPECT_EQ(speeds(0), std::vector<int>(joints, 2400)); // the back-off still runs at zero_rpm 300
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  const double step = 5.56 / 60 * mks::counts_per_rev * 0.017; // counts per cycle
  double lo = 1e9, hi = 0;
  for (int cycle = 0; cycle < 200; ++cycle) {
    for (auto &v : tgt)
      v += step;
    ASSERT_TRUE(bus.command(tgt, speed(step)));
    run(f, bus, 17);
    if (cycle >= 60)
      lo = std::min(lo, f.ax[5].rpm), hi = std::max(hi, f.ax[5].rpm);
  }
  EXPECT_GE(lo, 5.56 - 0.2);
  EXPECT_LE(hi, 5.56 + 0.2);
  for (size_t i = 0; i < joints; ++i)
    EXPECT_NEAR(f.ax[i].pos, tgt[i], 60) << i; // 1.3 deg motor
  const size_t from = f.sent.size();
  ASSERT_TRUE(bus.command(tgt, speed(2500))); // 540 rpm
  run(f, bus, 60);
  for (int v : speeds(from))
    EXPECT_LE(v, 3000); // top of the F5 speed field (manual 11.4)
  EXPECT_EQ(accs, std::set<int>{253}); // 236 = 20 ticks per rpm, so 20 / 8 per 1/8 rpm
}

TEST(MksBus, LagFromTheCruiseIsClosedByTheStop) {
  // The soft cruise correction tightens towards the stop, else a joint that fell behind arrives late with a jerk.
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  auto step = [](int c) { return 140.0 * std::clamp(std::min(c, 180 - c) / 30.0, 0.0, 1.0); };
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 180; ++cycle) { // the trajectory stops at cycle 180
    for (size_t i = 0; i < joints; ++i) {
      tgt[i] += step(cycle);
      f.ax[i].stuck = cycle >= 140 && cycle < 145; // falls ~700 counts behind just before the ramp down
    }
    ASSERT_TRUE(bus.command(tgt, speed((step(cycle) + step(cycle + 1)) / 2)));
    run(f, bus, 17);
  }
  for (size_t i = 0; i < joints; ++i)
    EXPECT_NEAR(f.ax[i].pos, tgt[i], 100) << i; // ~260 left at the cruise correction
}

TEST(MksBus, StreamingSendsSetpointsMoreOftenThanReadsAndStaysFresh) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  const size_t from = f.sent.size();
  uint32_t worst_age = 0;
  for (int cycle = 0; cycle < 60; ++cycle) { // 60 Hz, 1 s, every axis moving
    for (auto &v : tgt)
      v += 500;
    ASSERT_TRUE(bus.command(tgt, speed(500)));
    for (int k = 0; k < 17; ++k) {
      bus.tick(f.t);
      f.advance(1);
      if (cycle > 5)
        for (size_t i = 0; i < 5; ++i)
          worst_age = std::max(worst_age, uint32_t(f.t - bus.sample(i).stamp));
    }
  }
  size_t f5 = 0, rd = 0;
  for (size_t k = from; k < f.sent.size(); ++k)
    if (f.sent[k][1] == 1) {
      f5 += f.sent[k][2] == 0xF5;
      rd += f.sent[k][2] == 0x31;
    }
  EXPECT_GT(f5, rd * 3 / 2) << f5 << " F5 vs " << rd << " reads";
  EXPECT_LT(worst_age, 100u);
  for (size_t i = 0; i < 5; ++i)
    EXPECT_EQ(bus.sample(i).fault, 0) << i;
}

TEST(MksBus, PipelinedStreamsWithRespondOffAndStopsConfirmed) {
  // stream: pipelined. Respond goes off after homing; setpoints still move every axis and the stop is confirmed.
  auto f = drivers();
  Delayed d(f, 5);
  MksBus bus(d, joints_cfg());
  bus.set_pipelined(true);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  for (size_t i = 0; i < joints; ++i)
    EXPECT_EQ(f.ax[i].config[mks::cfg_respond], 0) << i;
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 60; ++cycle) { // 1 s at 60 Hz, +300 counts per cycle
    for (auto &v : tgt)
      v += 300;
    ASSERT_TRUE(bus.command(tgt, speed(300)));
    run(f, bus, 17);
  }
  for (int cycle = 0; cycle < 40; ++cycle) {
    ASSERT_TRUE(bus.command(tgt, still));
    run(f, bus, 17);
  }
  for (size_t i = 0; i < joints; ++i) {
    EXPECT_EQ(bus.sample(i).fault, 0) << i;
    EXPECT_NE(bus.sample(i).stamp_us, 0u) << i; // every reply carries its us sample time
    EXPECT_NEAR(f.ax[i].pos, tgt[i], 1.0) << i;
  }
  bus.stop();
  run(f, bus, 300);
  EXPECT_TRUE(bus.stopped());
  EXPECT_GE(f.stops(), joints); // one speed-0 frame per axis
}

TEST(MksBus, PipelinedFollowingErrorStillLatches) {
  auto f = drivers();
  Delayed d(f, 5);
  MksBus bus(d, joints_cfg());
  bus.set_pipelined(true);
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  f.ax[2].stuck = true; // J3: F5 accepted, the motor does not move
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos;
  for (int cycle = 0; cycle < 60; ++cycle) {
    for (auto &v : tgt)
      v += 300;
    ASSERT_TRUE(bus.command(tgt, speed(300)));
    run(f, bus, 17);
  }
  EXPECT_EQ(bus.sample(2).fault, uint16_t(Fault::following));
}

TEST(MksBus, PipelinedWritesEverySetpointWithoutWaitingForReplies) {
  // Same 1 s stream with replies 5 ms late: serial waits for each F5 reply, pipelined does not.
  auto setpoints = [](bool pipelined) {
    auto f = drivers();
    Delayed d(f, 5);
    MksBus bus(d, joints_cfg());
    bus.set_pipelined(pipelined);
    EXPECT_EQ(bus.home(order, ok, quiet), "");
    std::array<double, joints> tgt{};
    for (size_t i = 0; i < joints; ++i)
      tgt[i] = f.ax[i].pos;
    const size_t before = f.sent.size();
    for (int cycle = 0; cycle < 60; ++cycle) {
      for (auto &v : tgt)
        v += 300;
      bus.command(tgt, speed(300));
      run(f, bus, 17);
    }
    size_t n = 0;
    for (size_t k = before; k < f.sent.size(); ++k)
      n += f.sent[k].size() == 11 && f.sent[k][2] == 0xF5;
    return n;
  };
  const size_t serial = setpoints(false), pipe = setpoints(true);
  EXPECT_GT(pipe, serial * 3 / 2) << pipe << " pipelined vs " << serial << " serial F5 frames";
}
