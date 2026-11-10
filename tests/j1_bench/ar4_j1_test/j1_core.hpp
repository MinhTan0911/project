#pragma once
#include <errno.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
namespace ar4_j1 {
inline uint32_t elapsed(uint32_t now, uint32_t then) { return now - then; }
struct Config {
  bool isolated_bus_verified = false, read_verified = false,
       motion_verified = false, mechanics_verified = false,
       disable_safe = false;
  bool f5_verified = false, stop_verified = false;
  uint8_t address = 0;
  uint32_t baud = 0;
  const char *firmware = "unknown";
  uint32_t reply_ms = 0, fresh_ms = 0, stop_ms = 0, dwell_ms = 0,
           quarantine_ms = 0;
  uint32_t encoder_poll_ms = 0, status_poll_ms = 0, max_move_ms = 0,
           tracking_dwell_ms = 0;
  int32_t minimum = 0, maximum = 0;
  int64_t stable_counts = 0, tracking_error_units = 0, max_delta_counts = 0;
  uint16_t max_speed = 0;
  uint8_t max_acc = 0, stop_acc = 0;
  bool reads() const {
    return timing() && isolated_bus_verified && read_verified && address > 0 &&
           baud > 0 && reply_ms > 0 && quarantine_ms >= reply_ms &&
           fresh_ms > reply_ms && encoder_poll_ms > 0 && status_poll_ms > 0 &&
           firmware && strcmp(firmware, "unknown") != 0;
  }
  bool timing() const {
    return reply_ms < 0x80000000u && fresh_ms < 0x80000000u &&
           stop_ms < 0x80000000u && dwell_ms < 0x80000000u &&
           quarantine_ms < 0x80000000u && encoder_poll_ms < 0x80000000u &&
           status_poll_ms < 0x80000000u && tracking_dwell_ms < 0x80000000u;
  }
  bool motion() const {
    return reads() && motion_verified && mechanics_verified && f5_verified &&
           stop_verified && minimum < maximum && max_speed > 0 &&
           max_speed <= 3000 && max_acc > 0 && stop_acc > 0 &&
           stop_ms > fresh_ms && dwell_ms > 0 && dwell_ms < stop_ms &&
           fresh_ms > 4 * (uint64_t(status_poll_ms) + reply_ms) &&
           quarantine_ms >= reply_ms && max_move_ms > 0 &&
           max_move_ms < 0x80000000u && max_delta_counts > 0 &&
           tracking_error_units > 0 && tracking_dwell_ms > 0 &&
           stable_counts >= 0;
  }
};
struct Frame {
  uint8_t bytes[11]{};
  size_t size = 0;
};
inline uint8_t sum(const uint8_t *p, size_t n) {
  uint8_t s = 0;
  while (n--)
    s = uint8_t(s + *p++);
  return s;
}
inline Frame request(uint8_t a, uint8_t fn) {
  Frame f;
  f.bytes[0] = 0xFA;
  f.bytes[1] = a;
  f.bytes[2] = fn;
  f.size = 4;
  f.bytes[3] = sum(f.bytes, 3);
  return f;
}
inline Frame enable(uint8_t a, bool on) {
  Frame f = request(a, 0xF3);
  f.bytes[3] = on;
  f.size = 5;
  f.bytes[4] = sum(f.bytes, 4);
  return f;
}
inline Frame move(uint8_t a, int32_t target, uint16_t speed, uint8_t acc) {
  Frame f = request(a, 0xF5);
  f.size = 11;
  f.bytes[3] = speed >> 8;
  f.bytes[4] = speed;
  f.bytes[5] = acc;
  uint32_t u = uint32_t(target);
  for (int i = 0; i < 4; ++i)
    f.bytes[6 + i] = uint8_t(u >> (24 - 8 * i));
  f.bytes[10] = sum(f.bytes, 10);
  return f;
}
inline int64_t int48(const uint8_t *p) {
  uint64_t u = 0;
  for (int i = 0; i < 6; ++i)
    u = (u << 8) | p[i];
  if (u & (uint64_t(1) << 47))
    return -int64_t((uint64_t(1) << 48) - u);
  return int64_t(u);
}
inline int64_t int32_value(const uint8_t *p) {
  uint32_t u = 0;
  for (int i = 0; i < 4; ++i)
    u = (u << 8) | p[i];
  return (u & 0x80000000u) ? -int64_t(0x100000000ULL - u) : int64_t(u);
}
inline size_t reply_size(uint8_t fn) {
  switch (fn) {
  case 0x31:
    return 10;
  case 0x39:
    return 8;
  case 0xF1:
  case 0x3A:
  case 0x3E:
  case 0xF3:
  case 0xF5:
    return 5;
  default:
    return 0;
  }
}
struct Decoder {
  uint8_t data[11]{};
  size_t used = 0;
  uint32_t bad = 0;
  bool feed(uint8_t b, Frame &out) {
    if (!used) {
      if (b != 0xFB)
        return false;
      data[used++] = b;
      return false;
    }
    data[used++] = b;
    if (used < 3)
      return false;
    size_t n = reply_size(data[2]);
    if (!n) {
      ++bad;
      resync();
      return false;
    }
    if (used < n)
      return false;
    if (sum(data, n - 1) != data[n - 1]) {
      ++bad;
      resync();
      return false;
    }
    out.size = n;
    memcpy(out.bytes, data, n);
    used = 0;
    return true;
  }
  void resync() {
    size_t i = 1;
    while (i < used && data[i] != 0xFB)
      ++i;
    if (i < used) {
      memmove(data, data + i, used - i);
      used -= i;
    } else
      used = 0;
  }
  void reset() { used = 0; }
};
enum class Verb {
  Invalid,
  Help,
  Info,
  Status,
  PollOn,
  PollOff,
  Monitor,
  Plotter,
  Arm,
  Move,
  Stop,
  Disarm,
  Enable,
  Disable,
  Clear
};
struct Command {
  Verb verb = Verb::Invalid;
  int64_t arg[5]{};
};
inline bool number(const char *s, int64_t &v) {
  if (!s || !*s)
    return false;
  errno = 0;
  char *end = nullptr;
  long long n = strtoll(s, &end, 10);
  if (errno || *end)
    return false;
  v = n;
  return true;
}
inline Command parse(char *line) {
  Command c;
  char *words[8]{};
  size_t n = 0;
  char *save = nullptr;
  for (char *p = strtok_r(line, " \t\r", &save); p;
       p = strtok_r(nullptr, " \t\r", &save)) {
    if (n == 8)
      return c;
    words[n++] = p;
  }
  if (!n)
    return c;
  struct Name {
    const char *s;
    Verb v;
  };
  static const Name names[] = {
      {"help", Verb::Help},        {"info", Verb::Info},
      {"status", Verb::Status},    {"arm", Verb::Arm},
      {"stop", Verb::Stop},        {"disarm", Verb::Disarm},
      {"enable", Verb::Enable},    {"disable", Verb::Disable},
      {"clear_fault", Verb::Clear}};
  if (n == 1) {
    for (auto &a : names)
      if (!strcmp(words[0], a.s)) {
        c.verb = a.v;
        return c;
      }
  }
  if (n == 2 && !strcmp(words[0], "poll")) {
    if (!strcmp(words[1], "on"))
      c.verb = Verb::PollOn;
    if (!strcmp(words[1], "off"))
      c.verb = Verb::PollOff;
    return c;
  }
  if (n == 2 && !strcmp(words[0], "format")) {
    if (!strcmp(words[1], "monitor"))
      c.verb = Verb::Monitor;
    if (!strcmp(words[1], "plotter"))
      c.verb = Verb::Plotter;
    return c;
  }
  if (n == 6 && !strcmp(words[0], "move_counts")) {
    for (int i = 0; i < 5; ++i)
      if (!number(words[i + 1], c.arg[i]))
        return c;
    c.verb = Verb::Move;
  }
  return c;
}
struct Lines {
  char line[129]{};
  size_t used = 0;
  bool overflow = false;
  uint32_t rejected = 0;
  bool feed(char b, Command &c) {
    if (b == '\n') {
      if (overflow) {
        ++rejected;
        c = Command{};
      } else {
        line[used] = 0;
        c = parse(line);
        if (c.verb == Verb::Invalid)
          ++rejected;
      }
      used = 0;
      overflow = false;
      return true;
    }
    if ((uint8_t(b) < 32 && b != '\t' && b != '\r') || uint8_t(b) > 126) {
      overflow = true;
      return false;
    }
    if (used >= 128) {
      overflow = true;
      return false;
    }
    if (!overflow)
      line[used++] = b;
    return false;
  }
  void reset() {
    used = 0;
    overflow = false;
  }
};
enum class State { ReadOnly, Disarmed, Armed, Moving, Stopping, Fault };
enum class Fault {
  None,
  Limit,
  Estop,
  USB,
  Timeout,
  Stale,
  Protection,
  Reject,
  Deadline,
  Tracking,
  StopTimeout,
  DriverState
};
struct Sample {
  int64_t value = 0;
  uint32_t time = 0, serial = 0;
  bool valid = false;
};
struct Supervisor {
  double velocity_counts_s = 0;
  bool velocity_valid = false;
  Config cfg;
  State state = State::ReadOnly;
  Fault fault = Fault::None;
  Sample encoder, status, enabled, protection, shaft_error;
  bool connected = false, limit = false, estop = false, poll = true,
       plotter = false;
  bool stop_requested = false, stop_ack = false, stop_confirmed = false,
       stop_sent = false;
  bool pending = false, queued = false;
  uint8_t pending_fn = 0;
  uint32_t sent_at = 0, pending_generation = 0;
  Frame outgoing;
  Decoder decoder;
  uint32_t timeouts = 0, unmatched = 0, log_drop = 0, command_id = 0;
  uint32_t token = 0, token_at = 0, token_counter = 0, move_at = 0, move_ms = 0,
           stop_at = 0, stop_generation = 0;
  bool stop_expired = false;
  uint32_t move_generation = 0;
  uint32_t generation = 0, last_encoder_poll = 0, last_status_poll = 0,
           quarantine_at = 0;
  bool quarantine = false;
  bool prefer_encoder = false;
  uint8_t poll_index = 0;
  int64_t target = 0, stable_anchor = 0;
  uint32_t stable_at = 0, stable_samples = 0, tracking_at = 0;
  bool tracking = false;
  explicit Supervisor(Config c) : cfg(c) {
    if (cfg.motion())
      state = State::Disarmed;
  }
  bool fresh(const Sample &s, uint32_t now) const {
    return s.valid && elapsed(now, s.time) <= cfg.fresh_ms;
  }
  bool write_pending() const {
    return queued || (pending && (pending_fn == 0xF3 || pending_fn == 0xF5));
  }
  bool safe_feedback(uint32_t now) const {
    return fresh(encoder, now) && fresh(status, now) && fresh(enabled, now) &&
           fresh(protection, now) && fresh(shaft_error, now) &&
           status.value == 1 && protection.value == 0 && !limit && !estop;
  }
  bool idle() const {
    return state == State::Disarmed || state == State::ReadOnly;
  }
  void quarantine_start(uint32_t now) {
    quarantine = true;
    quarantine_at = now;
    decoder.reset();
  }
  void cancel(uint32_t now) {
    pending = false;
    queued = false;
    token = 0;
    quarantine_start(now);
  }
  void stop(uint32_t now) {
    token = 0;
    if (!cfg.motion())
      return;
    if (stop_requested && !stop_confirmed)
      return;
    cancel(now);
    stop_requested = true;
    stop_ack = false;
    stop_confirmed = false;
    stop_sent = false;
    stable_samples = 0;
    stop_expired = false;
    stop_at = now;
    stop_generation = ++generation;
    if (fault == Fault::None)
      state = State::Stopping;
  }
  void trip(Fault f, uint32_t now) {
    if (fault == Fault::None) {
      fault = f;
      stop(now);
    }
    state = State::Fault;
    token = 0;
  }
  void tick(uint32_t now, bool usb, bool ls, bool es) {
    limit = ls;
    estop = es;
    if (!usb || !fresh(encoder, now))
      velocity_valid = false;
    if (connected && !usb) {
      token = 0;
      if (state == State::Moving || state == State::Armed || write_pending())
        trip(Fault::USB, now);
    }
    connected = usb;
    if (cfg.motion() && ls)
      trip(Fault::Limit, now);
    if (cfg.motion() && es)
      trip(Fault::Estop, now);
    if (state == State::Armed && elapsed(now, token_at) >= 5000) {
      token = 0;
      state = State::Disarmed;
    }
    if (pending && elapsed(now, sent_at) >= cfg.reply_ms) {
      pending = false;
      ++timeouts;
      encoder.valid = false;
      quarantine_start(now);
      if (cfg.motion())
        trip(Fault::Timeout, now);
    }
    if (quarantine && elapsed(now, quarantine_at) >= cfg.quarantine_ms)
      quarantine = false;
    if (state == State::Moving) {
      if (!fresh(encoder, now) || !fresh(status, now) || !fresh(enabled, now) ||
          !fresh(protection, now) || !fresh(shaft_error, now))
        trip(Fault::Stale, now);
      else if (elapsed(now, move_at) >= move_ms)
        trip(Fault::Deadline, now);
      else {
        int64_t e = shaft_error.value;
        if (e < 0)
          e = -e;
        if (e > cfg.tracking_error_units) {
          if (!tracking) {
            tracking = true;
            tracking_at = now;
          } else if (elapsed(now, tracking_at) >= cfg.tracking_dwell_ms)
            trip(Fault::Tracking, now);
        } else
          tracking = false;
      }
    }
    if (stop_requested && !stop_confirmed &&
        elapsed(now, stop_at) >= cfg.stop_ms) {
      stop_expired = true;
      if (fault == Fault::None)
        fault = Fault::StopTimeout;
      state = State::Fault;
    }
    if (stop_confirmed &&
        (!fresh(encoder, now) || !fresh(status, now) || status.value != 1))
      stop_confirmed = false;
    if (stop_requested &&
        (!fresh(encoder, now) || !fresh(status, now) || status.value != 1))
      stable_samples = 0;
    confirm(now);
  }
  void confirm(uint32_t now) {
    if (!stop_requested || !stop_sent || stop_expired ||
        elapsed(now, stop_at) >= cfg.stop_ms || !fresh(encoder, now) ||
        !fresh(status, now) || status.value != 1 ||
        status.serial <= stop_generation || encoder.serial <= stop_generation)
      return;
    if (stable_samples >= 3 && elapsed(now, stable_at) >= cfg.dwell_ms) {
      stop_confirmed = true;
      stop_requested = false;
      quarantine_start(now);
      if (fault == Fault::None)
        state = State::Disarmed;
    }
  }
  bool command(const Command &c, uint32_t now) {
    switch (c.verb) {
    case Verb::Help:
    case Verb::Info:
    case Verb::Status:
      return true;
    case Verb::PollOn:
      poll = true;
      return true;
    case Verb::PollOff:
      poll = false;
      return true;
    case Verb::Monitor:
    case Verb::Plotter:
      if (!idle())
        return false;
      plotter = c.verb == Verb::Plotter;
      return true;
    case Verb::Stop:
      stop(now);
      return true;
    case Verb::Disarm:
      token = 0;
      if (state == State::Moving || state == State::Armed || write_pending())
        stop(now);
      return true;
    case Verb::Clear:
      if (fault == Fault::None || !stop_confirmed || !safe_feedback(now) ||
          pending || quarantine)
        return false;
      fault = Fault::None;
      state = State::Disarmed;
      return true;
    case Verb::Arm:
      if (!cfg.motion() || state != State::Disarmed || !connected ||
          write_pending() || quarantine || !safe_feedback(now) ||
          enabled.value != 1)
        return false;
      token = ++token_counter;
      if (!token)
        token = ++token_counter;
      token_at = now;
      state = State::Armed;
      return true;
    case Verb::Enable:
    case Verb::Disable:
      if (!cfg.motion() || state != State::Disarmed || !connected ||
          write_pending() || quarantine || !safe_feedback(now) ||
          (c.verb == Verb::Disable && (!cfg.disable_safe || !stop_confirmed)))
        return false;
      outgoing = enable(cfg.address, c.verb == Verb::Enable);
      queued = true;
      stop_confirmed = false;
      return true;
    case Verb::Move: {
      if (state != State::Armed || c.arg[0] != token ||
          elapsed(now, token_at) >= 5000)
        return false;
      token = 0;
      state = State::Disarmed;
      if (!cfg.motion() || !safe_feedback(now) || enabled.value != 1 ||
          !connected || write_pending() || quarantine ||
          encoder.value < cfg.minimum || encoder.value > cfg.maximum ||
          c.arg[1] < cfg.minimum || c.arg[1] > cfg.maximum ||
          c.arg[1] < INT32_MIN || c.arg[1] > INT32_MAX || c.arg[2] <= 0 ||
          c.arg[2] > cfg.max_speed || c.arg[3] <= 0 || c.arg[3] > cfg.max_acc ||
          c.arg[4] <= 0 || c.arg[4] > cfg.max_move_ms)
        return false;
      int64_t delta = c.arg[1] - encoder.value;
      if (delta < 0)
        delta = -delta;
      if (delta > cfg.max_delta_counts)
        return false;
      target = c.arg[1];
      move_ms = uint32_t(c.arg[4]);
      move_at = now;
      ++command_id;
      outgoing = move(cfg.address, int32_t(target), uint16_t(c.arg[2]),
                      uint8_t(c.arg[3]));
      queued = true;
      state = State::Moving;
      stop_confirmed = false;
      stop_requested = false;
      tracking = false;
      return true;
    }
    default:
      return false;
    }
  }
  bool next(uint32_t now, size_t room, Frame &f) {
    if (!cfg.reads())
      return false;
    if (stop_requested && !stop_sent) {
      if (room < 11)
        return false;
      pending = false;
      queued = false;
      f = move(cfg.address, 0, 0, cfg.stop_acc);
      stop_sent = true;
      sent_at = now;
      pending = true;
      pending_fn = 0xF5;
      pending_generation = ++generation;
      decoder.reset();
      return true;
    }
    if (pending || quarantine)
      return false;
    if (queued) {
      if (!connected) {
        queued = false;
        return false;
      }
      if (room < outgoing.size)
        return false;
      f = outgoing;
      queued = false;
    } else {
      uint8_t fn = 0;
      if (room < 4)
        return false;
      bool ed = elapsed(now, last_encoder_poll) >= cfg.encoder_poll_ms;
      bool sd = elapsed(now, last_status_poll) >= cfg.status_poll_ms;
      if (sd && (!ed || !prefer_encoder)) {
        prefer_encoder = true;
        static const uint8_t funcs[] = {0xF1, 0x3A, 0x3E, 0x39};
        fn = funcs[poll_index++ % 4];
        last_status_poll = now;
      } else if (ed) {
        prefer_encoder = false;
        fn = 0x31;
        last_encoder_poll = now;
      } else
        return false;
      f = request(cfg.address, fn);
    }
    pending = true;
    pending_fn = f.bytes[2];
    sent_at = now;
    pending_generation = ++generation;
    if (f.bytes[2] == 0xF5 && state == State::Moving)
      move_generation = pending_generation;
    return true;
  }
  void receive(uint8_t b, uint32_t now) {
    Frame f;
    if (!decoder.feed(b, f))
      return;
    if (f.bytes[1] == cfg.address && f.bytes[2] == 0xF5 && cfg.motion() &&
        (f.bytes[3] == 0 || f.bytes[3] == 3)) {
      trip(f.bytes[3] == 3 ? Fault::Limit : Fault::Reject, now);
      return;
    }
    if (f.bytes[1] != cfg.address || !pending || f.bytes[2] != pending_fn) {
      ++unmatched;
      return;
    }
    if ((f.bytes[2] == 0xF5 && f.bytes[3] > 3) ||
        (f.bytes[2] == 0xF3 && f.bytes[3] > 1)) {
      ++unmatched;
      return;
    }
    uint8_t fn = pending_fn;
    uint32_t seq = pending_generation;
    pending = false;
    if (fn == 0xF5) {
      if (f.bytes[3] == 0 || f.bytes[3] == 3)
        trip(f.bytes[3] == 3 ? Fault::Limit : Fault::Reject, now);
      else if (stop_sent && stop_requested)
        stop_ack = true;
      return;
    }
    if (fn == 0xF3) {
      if (f.bytes[3] != 1)
        trip(Fault::Reject, now);
      else {
        stop(now);
      }
      return;
    }
    Sample *s = nullptr;
    int64_t v = f.bytes[3];
    switch (fn) {
    case 0x31:
      s = &encoder;
      v = int48(f.bytes + 3);
      break;
    case 0xF1:
      s = &status;
      break;
    case 0x3A:
      s = &enabled;
      break;
    case 0x3E:
      s = &protection;
      break;
    case 0x39:
      s = &shaft_error;
      v = int32_value(f.bytes + 3);
      break;
    default:
      return;
    }
    if (fn == 0x31) {
      const uint32_t dt = elapsed(now, encoder.time);
      velocity_valid = fresh(encoder, now) && dt > 0;
      if (velocity_valid)
        velocity_counts_s = double(v - encoder.value) * 1000.0 / dt;
      if (!fresh(encoder, now))
        stable_samples = 0;
    }
    *s = Sample{v, now, seq, true};
    if (fn == 0xF1 && v != 1) {
      stable_samples = 0;
      stop_confirmed = false;
    }
    if (fn == 0x31 && stop_confirmed) {
      int64_t d = v - stable_anchor;
      if (d < 0)
        d = -d;
      if (d > cfg.stable_counts)
        stop_confirmed = false;
    }
    if (cfg.motion()) {
      if (fn == 0xF1 && (v == 0 || v >= 5))
        trip(Fault::DriverState, now);
      if (fn == 0x3E && v != 0)
        trip(Fault::Protection, now);
      if (fn == 0x3A && v != 1 && state == State::Moving)
        trip(Fault::Reject, now);
    }
    if (fn == 0x31 && stop_requested && stop_sent && seq > stop_generation) {
      int64_t d = v - stable_anchor;
      if (d < 0)
        d = -d;
      if (!stable_samples || d > cfg.stable_counts) {
        stable_anchor = v;
        stable_at = now;
        stable_samples = 1;
      } else
        ++stable_samples;
    }
    // Completion is independently measured, followed by the same explicit stop
    // verification.
    if (state == State::Moving && fresh(status, now) && status.value == 1 &&
        status.serial > move_generation && fn == 0x31) {
      int64_t d = target - v;
      if (d < 0)
        d = -d;
      if (d <= cfg.stable_counts)
        stop(now);
    }
    if (stop_confirmed &&
        (!fresh(encoder, now) || !fresh(status, now) || status.value != 1))
      stop_confirmed = false;
    if (stop_requested &&
        (!fresh(encoder, now) || !fresh(status, now) || status.value != 1))
      stable_samples = 0;
    confirm(now);
  }
};
} // namespace ar4_j1
