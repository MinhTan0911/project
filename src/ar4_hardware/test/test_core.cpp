#include "ar4_hardware/conversion.hpp"
#include "ar4_hardware/mock_bus.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <random>
using namespace ar4;
TEST(Protocol, CrcGoldenAndLittleEndian) {
  const char *s = "123456789";
  EXPECT_EQ(crc32(reinterpret_cast<const uint8_t *>(s), 9), 0xcbf43926u);
  Frame f;
  f.session = 0x12345678;
  f.sequence = 19;
  f.deadline = 100;
  f.type = Type::setpoint;
  put_double(f.payload.data(), 1.0);
  auto b = encode(f);
  EXPECT_EQ(b[4], 0x78);
  EXPECT_EQ(b[5], 0x56);
  EXPECT_EQ(b[22], 0xf0);
  EXPECT_EQ(b[23], 0x3f);
  Parser p;
  Frame out;
  int count = 0;
  for (auto v : b)
    if (p.feed(v, 10, out))
      ++count;
  EXPECT_EQ(count, 1);
  EXPECT_EQ(out.sequence, 19u);
  EXPECT_EQ(get_double(out.payload.data()), 1.0);
}
TEST(Protocol, FragmentCorruptionResynchronizationAndTimeout) {
  Parser p;
  Frame out, f;
  f.session = 3;
  auto b = encode(f);
  auto corrupt = b;
  corrupt[44] ^= 0x80;
  for (auto v : corrupt)
    EXPECT_FALSE(p.feed(v, 0, out));
  int n = 0;
  for (auto v : b)
    n += p.feed(v, 1, out);
  EXPECT_EQ(n, 1);
  EXPECT_GT(p.errors, 0u);
  for (size_t i = 0; i < 20; ++i)
    EXPECT_FALSE(p.feed(b[i], 2, out));
  n = 0;
  for (auto v : b)
    n += p.feed(v, 100, out);
  EXPECT_EQ(n, 1);
  for (size_t i = 0; i < frame_size - 1; ++i)
    EXPECT_FALSE(p.feed(b[i], 101 + uint32_t(i / 16), out));
  EXPECT_TRUE(p.feed(b[frame_size - 1], 101 + uint32_t((frame_size - 1) / 16), out));
}
TEST(Protocol, BoundedRandomNoiseRecovery) {
  Parser p;
  Frame f, out;
  std::mt19937 gen(123);
  for (int i = 0; i < 100000; ++i)
    p.feed(uint8_t(gen()), uint32_t(i / 64), out);
  auto b = encode(f);
  int n = 0;
  for (auto v : b)
    n += p.feed(v, 2000, out);
  EXPECT_EQ(n, 1);
}
TEST(Conversion, LinearReverseZeroAndNonlinearJ5) {
  Conversion c({-1, 1}, {1200, -800});
  EXPECT_DOUBLE_EQ(c.motor(0), 200);
  EXPECT_DOUBLE_EQ(c.joint(200), 0);
  Conversion j5({-1, 0, 0.5, 1}, {0, 100, 170, 300});
  for (double q = -1; q < 1; q += 0.01)
    EXPECT_NEAR(j5.joint(j5.motor(q)), q, 1e-12);
  EXPECT_THROW(j5.motor(1.1), std::out_of_range);
  EXPECT_THROW(j5.motor(std::numeric_limits<double>::quiet_NaN()),
               std::out_of_range);
  EXPECT_THROW((Conversion({0, 1, 2}, {0, 3, 2})), std::invalid_argument);
  EXPECT_THROW((Conversion({0, 1}, {0, 0})), std::invalid_argument);
  // joint speed -> motor speed: the local table slope
  EXPECT_DOUBLE_EQ(c.rate(0.3), -1000);
  EXPECT_DOUBLE_EQ(j5.rate(-0.5), 100);
  EXPECT_DOUBLE_EQ(j5.rate(0.25), 140);
  EXPECT_DOUBLE_EQ(j5.rate(1.0), 260); // the end point uses the last segment
}
TEST(Bridge, NonFiniteSetpointSpeedTrips) {
  MockBus bus;
  Bridge bridge(bus, true);
  for (uint32_t t = 0; t < 30; ++t)
    bridge.tick(t);
  Frame f;
  f.session = 7;
  bridge.receive(f, 30);
  f.type = Type::arm;
  f.sequence = 1;
  f.deadline = 100;
  ASSERT_EQ(bridge.receive(f, 30).type, Type::ack);
  f.type = Type::setpoint;
  f.sequence = 2;
  put_double(&f.payload[48 + 2 * 8], std::numeric_limits<double>::quiet_NaN()); // J3 speed
  EXPECT_EQ(bridge.receive(f, 30).payload[0], uint8_t(Fault::invalid));
  EXPECT_EQ(bridge.fault(), Fault::invalid);
  EXPECT_FALSE(bridge.armed());
}
struct Rig : testing::Test {
  MockBus bus;
  Bridge bridge{bus, true};
  uint32_t now{30}, seq{0};
  void SetUp() override {
    for (uint32_t t = 0; t <= now; ++t)
      bridge.tick(t);
    Frame f;
    f.session = 42;
    EXPECT_EQ(bridge.receive(f, now).type, Type::ack);
  }
  Frame request(Type type, uint32_t deadline = 100) {
    Frame f;
    f.type = type;
    f.session = 42;
    f.sequence = ++seq;
    f.deadline = deadline;
    return f;
  }
  void arm() {
    EXPECT_EQ(bridge.receive(request(Type::arm), now).type, Type::ack);
  }
};
TEST_F(Rig, SessionSequenceExpiryAndNoReplay) {
  arm();
  auto f = request(Type::setpoint);
  put_double(f.payload.data(), 500);
  EXPECT_EQ(bridge.receive(f, now).type, Type::ack);
  EXPECT_EQ(bridge.receive(f, now).payload[0], uint8_t(Fault::sequence));
  f.sequence++;
  f.session = 43;
  EXPECT_EQ(bridge.receive(f, now).payload[0], uint8_t(Fault::session));
  f = request(Type::setpoint, now);
  EXPECT_EQ(bridge.receive(f, now).payload[0], uint8_t(Fault::expired));
  EXPECT_FALSE(bridge.armed());
  Frame hello;
  hello.session = 99;
  bridge.receive(hello, now);
  EXPECT_EQ(bridge.fault(), Fault::expired);
}
TEST_F(Rig, DynamicFeedbackAndLatestSetpoint) {
  arm();
  for (uint32_t t = 31; t < 95; ++t) {
    if (t % 10 == 0) {
      auto f = request(Type::setpoint, t + 80);
      for (size_t i = 0; i < 6; ++i)
        put_double(&f.payload[i * 8], 500);
      EXPECT_EQ(bridge.receive(f, t).type, Type::ack);
    }
    bridge.tick(t);
  }
  EXPECT_GT(bus.sample(0).encoder, 0);
  EXPECT_LT(bus.sample(0).encoder, 500);
  auto f = bridge.feedback(95);
  EXPECT_GT(u32(&f.payload[8]), 0u);
  EXPECT_EQ(f.payload[14], 1);
}
TEST_F(Rig, HostLossStopsAndLatches) {
  arm();
  for (uint32_t t = 31; t <= 101; ++t)
    bridge.tick(t);
  EXPECT_EQ(bridge.fault(), Fault::host_timeout);
  for (uint32_t t = 102; t < 120; ++t)
    bridge.tick(t);
  EXPECT_TRUE(bus.stopped());
  EXPECT_FALSE(bridge.armed());
}
TEST_F(Rig, LostDriverInvalidatesFeedbackAndStops) {
  arm();
  bus.missing_driver = 2;
  for (uint32_t t = 31; t < 95; ++t)
    bridge.tick(t);
  EXPECT_FALSE(bus.sample(2).valid);
  EXPECT_EQ(bridge.fault(), Fault::stale);
  EXPECT_FALSE(bus.stopped());
}
TEST_F(Rig, LimitAndEstopAreLocalAndLatched) {
  arm();
  bridge.inputs(2, false);
  EXPECT_FALSE(bridge.armed());
  EXPECT_FALSE(bus.stopped());
  for (uint32_t t = 31; t < 50; ++t)
    bridge.tick(t);
  EXPECT_TRUE(bus.stopped());
  bridge.inputs(0, false);
  EXPECT_EQ(bridge.receive(request(Type::arm), now).payload[0],
            uint8_t(Fault::limit));
  Bridge other(bus, true);
  other.inputs(0, true);
  other.inputs(0, false);
  EXPECT_EQ(other.fault(), Fault::estop);
}
TEST_F(Rig, BusLossCannotConfirmStop) {
  arm();
  bus.bus_down = true;
  bridge.inputs(0, true);
  EXPECT_FALSE(bus.stopped());
  EXPECT_EQ(bridge.feedback(now).payload[95], 0);
}
TEST_F(Rig, RebootAndReconnectRequireNewSessionAndArm) {
  arm();
  auto f = request(Type::setpoint);
  Bridge reboot(bus, true);
  EXPECT_EQ(reboot.receive(f, now).payload[0], uint8_t(Fault::session));
  EXPECT_FALSE(reboot.armed());
  Frame hello;
  hello.session = 84;
  reboot.receive(hello, now);
  EXPECT_FALSE(reboot.armed());
  EXPECT_EQ(reboot.receive(f, now).payload[0], uint8_t(Fault::session));
}
TEST(Bridge, UnverifiedHardwareCannotArmOrClaimStopped) {
  UnverifiedBus bus;
  Bridge b(bus);
  Frame f;
  f.session = 1;
  b.receive(f, 1);
  f.type = Type::arm;
  f.sequence = 1;
  f.deadline = 70;
  EXPECT_EQ(b.receive(f, 1).payload[0], uint8_t(Fault::unverified));
  auto feedback = b.feedback(1);
  EXPECT_EQ(feedback.payload[14], 0);
  EXPECT_EQ(feedback.payload[92], 0);
  EXPECT_EQ(feedback.payload[95], 0);
}
TEST(Bridge, ClockWrapDeadline) {
  MockBus bus;
  Bridge bridge(bus, true);
  for (uint32_t i = 0; i < 30; ++i)
    bridge.tick(0xffffffe0u + i);
  Frame f;
  f.session = 12;
  bridge.receive(f, 0xfffffffeu);
  f.type = Type::arm;
  f.sequence = 1;
  f.deadline = 40;
  EXPECT_EQ(bridge.receive(f, 0xfffffffeu).type, Type::ack);
  bridge.tick(41);
  EXPECT_EQ(bridge.fault(), Fault::host_timeout);
}

TEST_F(Rig, DuplicateHelloCannotResetSequenceFence) {
  arm();
  auto move = request(Type::setpoint);
  EXPECT_EQ(bridge.receive(move, now).type, Type::ack);
  Frame hello;
  hello.session = 42;
  EXPECT_EQ(bridge.receive(hello, now).type, Type::ack);
  EXPECT_FALSE(bridge.armed());
  EXPECT_EQ(bridge.receive(move, now).payload[0], uint8_t(Fault::sequence));
  hello.session = 84;
  EXPECT_EQ(bridge.receive(hello, now).payload[0], uint8_t(Fault::session));
  EXPECT_EQ(bridge.fault(), Fault::session);
}
TEST_F(Rig, StopRequiresPostRequestMeasuredConfirmation) {
  arm();
  bridge.receive(request(Type::stop), now);
  EXPECT_FALSE(bus.stopped());
  for (uint32_t t = 31; t < 50; ++t)
    bridge.tick(t);
  EXPECT_TRUE(bus.stopped());
}

TEST_F(Rig, SequenceWrapRequiresReinitialization) {
  auto f = request(Type::stop);
  f.sequence = 0xffffffffu;
  EXPECT_EQ(bridge.receive(f, now).type, Type::ack);
  f.sequence = 0;
  EXPECT_EQ(bridge.receive(f, now).payload[0], uint8_t(Fault::sequence));
}
TEST(Mock, NewestUnsentTargetReplacesOldAndStopDiscardsPending) {
  MockBus bus;
  for (uint32_t t = 0; t < 20; ++t)
    bus.tick(t);
  std::array<double, joints> target;
  target.fill(1000);
  bus.command(target, {});
  target.fill(-1000);
  bus.command(target, {});
  for (uint32_t t = 20; t < 60; ++t)
    bus.tick(t);
  EXPECT_LT(bus.sample(0).encoder, 0);
  target.fill(2000);
  bus.command(target, {});
  bus.stop();
  const double held = bus.sample(0).encoder;
  for (uint32_t t = 60; t < 120; ++t)
    bus.tick(t);
  EXPECT_LT(bus.sample(0).encoder, 0);
  EXPECT_NEAR(bus.sample(0).encoder, held, 2);
  EXPECT_TRUE(bus.stopped());
}
