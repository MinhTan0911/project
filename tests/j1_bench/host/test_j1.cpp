#include "../ar4_j1_test/j1_core.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
using namespace ar4_j1;
Config verified() {
  Config c;
  c.isolated_bus_verified = c.read_verified = c.motion_verified =
      c.mechanics_verified = c.f5_verified = c.stop_verified = true;
  c.disable_safe = true;
  c.address = 1;
  c.baud = 115200;
  c.firmware = "FAKE-v1-not-hardware";
  c.reply_ms = 12;
  c.fresh_ms = 250;
  c.stop_ms = 600;
  c.dwell_ms = 30;
  c.quarantine_ms = 20;
  c.encoder_poll_ms = 5;
  c.status_poll_ms = 10;
  c.max_move_ms = 2000;
  c.tracking_dwell_ms = 100;
  c.minimum = -5000;
  c.maximum = 5000;
  c.stable_counts = 1;
  c.tracking_error_units = 1000;
  c.max_delta_counts = 5000;
  c.max_speed = 20;
  c.max_acc = 20;
  c.stop_acc = 4;
  return c;
}
Command cmd(const char *s) {
  char b[256];
  snprintf(b, sizeof(b), "%s", s);
  return parse(b);
}
Frame reply(uint8_t fn, int64_t v, uint8_t address = 1) {
  Frame f;
  f.size = reply_size(fn);
  f.bytes[0] = 0xFB;
  f.bytes[1] = address;
  f.bytes[2] = fn;
  size_t data = f.size - 4;
  uint64_t u = uint64_t(v);
  for (size_t i = 0; i < data; ++i)
    f.bytes[3 + i] = uint8_t(u >> (8 * (data - 1 - i)));
  f.bytes[f.size - 1] = sum(f.bytes, f.size - 1);
  return f;
}
struct Delivery {
  uint32_t due;
  Frame frame;
};
struct Rig {
  Supervisor s;
  uint32_t now = 0;
  int64_t position = 120, target = 120;
  bool running = false, usb = true, ls = false, es = false, bus = true,
       reject = false, corrupt = false;
  uint32_t stop_due = 0;
  bool stopping = false;
  uint32_t delay = 3;
  size_t room = 64;
  unsigned moves = 0, stops = 0;
  std::vector<Delivery> replies;
  std::vector<uint8_t> opcodes;
  explicit Rig(Config c = verified()) : s(c) {}
  void schedule(Frame f, uint32_t d) { replies.push_back({now + d, f}); }
  void transmit(const Frame &f) {
    uint8_t fn = f.bytes[2];
    opcodes.push_back(fn);
    if (!bus)
      return;
    int64_t v = 0;
    switch (fn) {
    case 0x31:
      v = position;
      break;
    case 0x39:
      v = 0;
      break;
    case 0xF1:
      v = running ? 3 : 1;
      break;
    case 0x3A:
      v = 1;
      break;
    case 0x3E:
      v = 0;
      break;
    case 0xF3:
      v = 1;
      break;
    case 0xF5:
      if (f.bytes[3] == 0 && f.bytes[4] == 0) {
        ++stops;
        stopping = true;
        stop_due = now + 15;
      } else {
        ++moves;
        target = int32_value(f.bytes + 6);
        running = true;
      }
      v = reject ? 0 : 1;
      break;
    default:
      assert(false);
    }
    Frame r = reply(fn, v);
    if (corrupt)
      r.bytes[r.size - 1] ^= 1;
    schedule(r, delay);
  }
  void step() {
    ++now;
    if (running) {
      int64_t d = target - position;
      position += std::max<int64_t>(-3, std::min<int64_t>(3, d));
      if (position == target)
        running = false;
    }
    if (stopping && elapsed(now, stop_due) < 0x80000000u) {
      running = false;
      stopping = false;
      target = position;
    }
    s.tick(now, usb, ls, es);
    for (size_t i = 0; i < replies.size();) {
      if (elapsed(now, replies[i].due) < 0x80000000u) {
        for (size_t j = 0; j < replies[i].frame.size; ++j)
          s.receive(replies[i].frame.bytes[j], now);
        replies.erase(replies.begin() + i);
      } else
        ++i;
    }
    Frame f;
    if (s.next(now, room, f))
      transmit(f);
  }
  void run(unsigned n) {
    while (n--)
      step();
  }
  bool arm() {
    for (unsigned i = 0; i < 500; ++i) {
      if (s.command(cmd("arm"), now))
        return true;
      step();
    }
    return false;
  }
  bool move_to(int count, int ms = 1000) {
    char b[128];
    snprintf(b, sizeof(b), "move_counts %lu %d 10 4 %d", (unsigned long)s.token,
             count, ms);
    return s.command(cmd(b), now);
  }
};
void codec() {
  auto f = move(1, 16384, 600, 2);
  const uint8_t golden[] = {0xFA, 1, 0xF5, 2, 0x58, 2, 0, 0, 0x40, 0, 0x8C};
  assert(!memcmp(f.bytes, golden, 11));
  f = move(1, -16384, 600, 2);
  assert(f.bytes[10] == 0x0A);
  f = move(1, 0, 0, 4);
  assert(f.bytes[10] == 0xF4);
  for (auto v : {int64_t(0), int64_t(1), int64_t(-1),
                 int64_t(140737488355327LL), int64_t(-140737488355328LL)}) {
    Frame r = reply(0x31, v), out;
    Decoder d;
    bool done = false;
    for (size_t i = 0; i < r.size; ++i)
      done = d.feed(r.bytes[i], out);
    assert(done && int48(out.bytes + 3) == v);
  }
  for (auto v : {int64_t(INT32_MIN), int64_t(INT32_MAX), int64_t(-1)}) {
    Frame r = reply(0x39, v);
    assert(r.size == 8 && int32_value(r.bytes + 3) == v);
  }
  Decoder d;
  Frame out, r = reply(0x31, 123);
  for (uint8_t b : request(1, 0x31).bytes)
    d.feed(b, out);
  r.bytes[9] ^= 1;
  for (size_t i = 0; i < r.size; ++i)
    d.feed(r.bytes[i], out);
  assert(d.bad);
  r = reply(0x31, 456);
  bool ok = false;
  for (size_t i = 0; i < r.size; ++i)
    ok = d.feed(r.bytes[i], out);
  assert(ok && int48(out.bytes + 3) == 456);
  for (int i = 0; i < 20; ++i) {
    for (size_t j = 0; j < r.size; ++j)
      ok = d.feed(r.bytes[j], out);
    assert(ok);
  }
  f = move(1, INT32_MIN, 1, 1);
  assert(int32_value(f.bytes + 6) == INT32_MIN);
  f = move(1, INT32_MAX, 1, 1);
  assert(int32_value(f.bytes + 6) == INT32_MAX);
}
void parser() {
  assert(cmd("move_counts 1 22 2 3 100").verb == Verb::Move);
  for (const char *s : {"arm x", "move_counts 1 NaN 2 3 4",
                        "move_counts 1 9223372036854775808 2 3 4", "unknown",
                        "move_counts 1 2 3 4 5 extra"})
    assert(cmd(s).verb == Verb::Invalid);
  Lines l;
  Command c;
  for (int i = 0; i < 130; ++i)
    l.feed('a', c);
  assert(l.feed('\n', c) && c.verb == Verb::Invalid);
  const char malformed[] = {'a', 'r', 'm', 0, 'x', '\n'};
  for (char b : malformed)
    l.feed(b, c);
  assert(c.verb == Verb::Invalid);
  for (char b : std::string("arm\r\n"))
    l.feed(b, c);
  assert(c.verb == Verb::Arm);
}
void gates() {
  Rig r(Config{});
  r.run(100);
  assert(r.opcodes.empty());
  assert(!r.s.command(cmd("arm"), r.now));
  r.s.command(cmd("stop"), r.now);
  assert(r.opcodes.empty());
  auto c = verified();
  c.motion_verified = false;
  Rig ro(c);
  ro.run(400);
  for (auto fn : ro.opcodes)
    assert(fn == 0x31 || fn == 0x39 || fn == 0xF1 || fn == 0x3A || fn == 0x3E);
  assert(!ro.s.command(cmd("enable"), ro.now));
  assert(!ro.arm());
  c = verified();
  c.isolated_bus_verified = false;
  assert(!c.reads());
  c = verified();
  c.address = 0;
  assert(!c.reads());
  c = verified();
  c.reply_ms = 0x80000000;
  assert(!c.motion());
  c = verified();
  c.dwell_ms = c.stop_ms;
  assert(!c.motion());
}
void dynamic_move() {
  Rig r;
  r.run(300);
  assert(r.s.encoder.value == 120 && r.s.encoder.value != r.s.target);
  assert(r.arm());
  uint32_t token = r.s.token;
  assert(r.move_to(300));
  assert(!r.move_to(400));
  r.run(350);
  assert(r.moves == 1 && r.stops == 1);
  assert(r.position == 300 && r.s.stop_confirmed &&
         r.s.state == State::Disarmed);
  assert(r.s.command(cmd("arm"), r.now) || r.arm());
  assert(r.s.token != token);
  r.run(5100);
  assert(r.s.token == 0 && r.s.state == State::Disarmed);
}
void failures() {
  for (int which = 0; which < 7; ++which) {
    Rig r;
    r.run(300);
    assert(r.arm());
    assert(r.move_to(4000, 1000));
    r.run(10);
    if (which == 0)
      r.ls = true;
    if (which == 1)
      r.es = true;
    if (which == 2)
      r.usb = false;
    if (which == 3)
      r.bus = false;
    if (which == 4)
      r.corrupt = true;
    if (which == 5) {
      r.s.move_ms = 10;
    }
    if (which == 6) {
      r.schedule(reply(0xF5, 0), 0);
    }
    r.run(300);
    assert(r.s.state == State::Fault && r.moves == 1);
    assert(r.s.token == 0);
    if (which == 3 || which == 4)
      assert(!r.s.stop_confirmed);
    r.usb = true;
    r.ls = false;
    r.es = false;
    r.run(50);
    assert(r.moves == 1 && r.s.state == State::Fault);
  }
}
void stop_evidence() {
  Rig r;
  r.run(300);
  assert(r.arm());
  assert(r.move_to(4000));
  r.run(20);
  r.s.command(cmd("stop"), r.now);
  r.run(2);
  assert(!r.s.stop_confirmed);
  r.schedule(reply(0xF5, 2), 0);
  r.run(2);
  assert(!r.s.stop_confirmed);
  r.run(300);
  assert(r.s.stop_confirmed);
  Rig lost;
  lost.run(300);
  assert(lost.arm());
  assert(lost.move_to(4000));
  lost.run(10);
  lost.bus = false;
  lost.s.command(cmd("stop"), lost.now);
  lost.run(700);
  assert(lost.s.stop_expired && !lost.s.stop_confirmed);
  lost.bus = true;
  lost.run(500);
  assert(!lost.s.stop_confirmed &&
         !lost.s.command(cmd("clear_fault"), lost.now));
}
void fairness_wrap() {
  Rig r;
  r.delay = 7;
  r.now = UINT32_MAX - 100;
  r.run(500);
  assert(r.s.fresh(r.s.encoder, r.now) && r.s.fresh(r.s.status, r.now) &&
         r.s.fresh(r.s.shaft_error, r.now));
  assert(r.arm());
  assert(r.move_to(4000, 80));
  r.run(250);
  assert(r.s.fault == Fault::Deadline);
  assert(r.moves == 1);
  Rig blocked;
  blocked.run(300);
  assert(blocked.arm());
  blocked.room = 0;
  assert(blocked.move_to(1000, 50));
  blocked.run(60);
  assert(blocked.s.fault == Fault::Deadline && blocked.moves == 0);
  blocked.room = 64;
  blocked.run(300);
  assert(blocked.moves == 0 && blocked.stops == 1);
}
void regression() {
  for (bool pending_enable : {false, true})
    for (bool disconnect : {false, true}) {
      Rig enable_rig;
      enable_rig.run(300);
      assert(enable_rig.s.command(cmd("enable"), enable_rig.now));
      if (pending_enable) {
        enable_rig.run(2);
        assert(enable_rig.s.pending_fn == 0xF3);
      }
      if (disconnect) {
        enable_rig.usb = false;
        enable_rig.step();
      } else
        enable_rig.s.command(cmd("disarm"), enable_rig.now);
      enable_rig.run(100);
      assert(enable_rig.stops == 1 && enable_rig.s.token == 0);
      assert(std::count(enable_rig.opcodes.begin(), enable_rig.opcodes.end(),
                        0xF3) == (pending_enable ? 1 : 0));
    }
  Rig r;
  r.run(300);
  assert(!r.s.command(cmd("disable"), r.now));
  assert(r.s.command(cmd("enable"), r.now));
  r.usb = false;
  r.step();
  assert(r.moves == 0);
  assert(std::count(r.opcodes.begin(), r.opcodes.end(), 0xF3) == 0);
  assert(r.stops == 1 && r.s.fault == Fault::USB);
  Rig bounds;
  bounds.run(300);
  assert(bounds.arm());
  bounds.s.cfg.max_delta_counts = 5;
  assert(!bounds.move_to(300));
  assert(bounds.s.token == 0);
  bounds.s.cfg.max_delta_counts = 5000;
  assert(bounds.arm());
  bounds.s.enabled.value = 0;
  assert(!bounds.move_to(300));
  Rig semantic;
  semantic.run(300);
  semantic.s.pending = true;
  semantic.s.pending_fn = 0xF5;
  auto f = reply(0xF5, 255);
  for (size_t j = 0; j < f.size; ++j)
    semantic.s.receive(f.bytes[j], semantic.now);
  assert(semantic.s.pending && !semantic.s.stop_ack);
  Rig stop;
  stop.run(300);
  stop.s.command(cmd("stop"), stop.now);
  stop.run(300);
  assert(stop.s.stop_confirmed);
  stop.s.status = Sample{3, stop.now, 1000, true};
  stop.s.tick(stop.now, true, false, false);
  assert(!stop.s.stop_confirmed);
  Supervisor exact(verified());
  exact.stop_requested = exact.stop_sent = true;
  exact.stop_at = 1;
  exact.stop_generation = 1;
  exact.stable_samples = 3;
  exact.stable_at = 2;
  exact.encoder = Sample{0, 601, 3, true};
  exact.status = Sample{1, 601, 4, true};
  exact.confirm(601);
  assert(!exact.stop_confirmed);
  Supervisor gap(verified());
  gap.stop_requested = gap.stop_sent = true;
  gap.stop_at = 100;
  gap.stop_generation = 1;
  gap.stable_samples = 3;
  gap.stable_at = 100;
  gap.encoder = Sample{0, 100, 3, true};
  gap.status = Sample{1, 100, 4, true};
  gap.tick(351, true, false, false);
  assert(gap.stable_samples == 0 && !gap.stop_confirmed);
  Rig late;
  late.run(300);
  assert(late.arm());
  assert(late.move_to(300));
  late.run(350);
  assert(late.s.stop_confirmed);
  assert(late.arm());
  assert(late.move_to(1000));
  late.run(1);
  auto late_reply = reply(0xF5, 2);
  for (size_t k = 0; k < late_reply.size; ++k)
    late.s.receive(late_reply.bytes[k], late.now);
  assert(late.s.state == State::Moving && !late.s.stop_confirmed);
  late.run(30);
  assert(late.s.state == State::Moving);
  Rig wrong;
  wrong.run(300);
  wrong.s.pending = true;
  wrong.s.pending_fn = 0x31;
  auto old = wrong.s.encoder;
  f = reply(0x31, 999, 2);
  for (size_t j = 0; j < f.size; ++j)
    wrong.s.receive(f.bytes[j], wrong.now);
  assert(wrong.s.encoder.value == old.value &&
         wrong.s.encoder.time == old.time);
}
int main() {
  regression();
  puts("PASS enable-disconnect/envelope/disabled/semantic/confirmation "
       "regressions");
  codec();
  puts("PASS codec golden/sign/checksum/noise/echo/concatenation");
  parser();
  puts("PASS parser bounds/control/overflow/numbers");
  gates();
  puts("PASS fail-closed read/motion/address/isolation/timing gates");
  dynamic_move();
  puts("PASS dynamic encoder finite move/token expiry/no replay");
  failures();
  puts("PASS LS/E-stop/USB/bus/corrupt/deadline/async rejection faults");
  stop_evidence();
  puts("PASS independent stop evidence/late F5/stop timeout lock");
  fairness_wrap();
  puts("PASS delayed UART/fair polling/wrap/TX-full deadline");
}
