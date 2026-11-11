// MKS codec + MksBus against simulated drivers on virtual time (no serial, no hardware).
#include "ar4_hardware/mks_bus.hpp"
#include <gtest/gtest.h>
#include <deque>
#include <map>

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
  double hard_stop{1e18};
  double overshoot{0}; // counts past the switch before settling back onto it
  uint32_t zero_delay_ms{0}, at_switch_ms{0}; // driver zeroes the axis this long after stopping on the switch // |axis offset from start| where the mechanism blocks homing
  Bytes config = Bytes(mks::config_len, 0);
  bool releases{false}; // switch opens again shortly after the stop (joint resting on its edge)
  bool on_switch() const {
    return has_switch && (pos - switch_at) * approach >= 0 && !(releases && at_switch_ms > 40);
  }
  FakeAxis() {
    config[mks::cfg_mode] = 5;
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
    const uint8_t code = f[2];
    Bytes data;
    if (code == 0x47) {
      data = a.config;
    } else if (code == 0x31) {
      const auto v = int64_t(std::llround(a.pos));
      for (int i = 5; i >= 0; --i)
        data.push_back(uint8_t(v >> (8 * i)));
    } else if (code == 0x34) {
      data = {uint8_t(a.on_switch())};
    } else if (code == 0x91) {
      a.homing = true;
      a.backing = a.on_switch(); // manual 5.4: back off a closed switch first
      a.start = a.pos;
      data = {1};
    } else if (code == 0xF5) {
      const int rpm = f[3] << 8 | f[4];
      const int32_t axis = int32_t(uint32_t(f[6]) << 24 | uint32_t(f[7]) << 16 | uint32_t(f[8]) << 8 | f[9]);
      if (a.refuse) {
        data = {0};
      } else {
        a.homing = false;
        if (rpm == 0)
          a.target = a.pos;
        else
          a.target = axis, a.rpm = rpm;
        data = {1};
      }
    } else {
      return true;
    }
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
        a.pos -= a.approach * a.hm_rpm / 60.0 * mks::counts_per_rev * dt;
        if ((a.pos - a.switch_at) * a.approach < -200)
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
          a.homing = false;
        } else {
          a.pos = next;
        }
        continue;
      }
      if (a.stuck)
        continue; // blocked joint: F5 accepted, motor does not move
      const double step = a.rpm / 60.0 * mks::counts_per_rev * dt, e = a.target - a.pos;
      a.pos = std::abs(e) <= step ? a.target : a.pos + (e > 0 ? step : -step);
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
} // namespace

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

TEST(MksBus, HomingMeasuresSignAndMovesHomeDistanceAwayFromSwitch) {
  auto f = drivers();
  const auto cfg = joints_cfg();
  MksBus bus(f, cfg);
  ASSERT_EQ(bus.check_config(), "");
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  ASSERT_TRUE(bus.homed());
  for (size_t i = 0; i < joints; ++i) {
    const int approach = f.ax[i].approach;
    EXPECT_EQ(bus.sign(i), (cfg[i].home_rad < 0 ? -1 : 1) * approach) << i;
    // joint 0 = |home| away from the switch, on the side opposite the approach
    const double expect = -approach * std::abs(cfg[i].home_rad) * cfg[i].counts_per_rad();
    EXPECT_NEAR(f.ax[i].pos, expect, 16.5) << i;
    // and the joint formula maps it to 0
    EXPECT_NEAR(cfg[i].home_rad + f.ax[i].pos / (bus.sign(i) * cfg[i].counts_per_rad()), 0, 1e-3) << i;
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
  EXPECT_LT(f.t - t0, 3000u); // seconds, not the 120 s timeout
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
    ASSERT_TRUE(bus.command(tgt));
    run(f, bus, 17);
  }
  run(f, bus, 300);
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
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  run(f, bus, 200);
  f.ax[2].silent = true;
  run(f, bus, 300);
  EXPECT_FALSE(bus.sample(2).valid);
  EXPECT_EQ(bus.sample(2).fault, uint16_t(Fault::driver));
  for (size_t i : {0, 1, 3, 4, 5}) {
    EXPECT_TRUE(bus.sample(i).valid) << i;
    EXPECT_LT(uint32_t(f.t - bus.sample(i).stamp), 100u) << i;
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
  ASSERT_TRUE(bus.command(tgt));
  run(f, bus, 300);
  EXPECT_FALSE(bus.sample(4).valid);
  EXPECT_EQ(bus.sample(4).fault, uint16_t(Fault::invalid));
}

TEST(MksBus, StopHoldsAndIsConfirmed) {
  auto f = drivers();
  MksBus bus(f, joints_cfg());
  ASSERT_EQ(bus.home(order, ok, quiet), "");
  std::array<double, joints> tgt{};
  for (size_t i = 0; i < joints; ++i)
    tgt[i] = f.ax[i].pos + 200000; // far away
  ASSERT_TRUE(bus.command(tgt));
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
    ASSERT_TRUE(bus.command(tgt));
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
  ASSERT_TRUE(bus.command(tgt));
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
    EXPECT_NEAR(f.ax[i].pos, -f.ax[i].approach * std::abs(cfg[i].home_rad) * cfg[i].counts_per_rad(), 20) << i;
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
