#pragma once
// MKS SERVO42D/57D/28D/35D RS485 "FA/FB" codec, manual V1.0.6 (docs/vendor), same rules as
// scripts/mks_rs485.py (bench-checked 2026-11-10 for 0x31/0x47/0x48 replies).
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ar4::mks {
constexpr int32_t counts_per_rev = 0x4000; // cmd 31 / F5 axis units per motor turn
constexpr size_t config_len = 34;          // cmd 47 data bytes (bench == manual)
// cmd 47 data offsets used by the backend pre-check
constexpr size_t cfg_mode = 0, cfg_mstep = 4, cfg_respond = 13, cfg_active = 14, cfg_hmtrig = 17,
                 cfg_hmspeed = 19 /* 2 bytes */, cfg_endlimit = 21, cfg_hmmode = 26;
// Serial closed-loop modes the bus accepts, per joint (others: pulse input, or no encoder loop).
constexpr uint8_t mode_sr_close = 4; // fixed current (Ma): smoother, warmer motor
constexpr uint8_t mode_sr_vfoc = 5;  // current follows the load, Ma is the ceiling

inline uint8_t checksum(const uint8_t *p, size_t n) {
  unsigned s = 0;
  for (size_t i = 0; i < n; ++i)
    s += p[i];
  return uint8_t(s);
}
// F5 speed, HmSpeed and the acc ramp count in speed units: 1 rpm at MStep 16/32/64, 1/8 rpm at 128
// (manual V1.0.9 9.1: 1200 runs 150 rpm). 0 = a subdivision this code does not use.
inline uint16_t units_per_rpm(uint8_t mstep) {
  return mstep == 16 || mstep == 32 || mstep == 64 ? 1 : mstep == 128 ? 8 : 0;
}
// acc sets the time per speed unit, (256 - acc) x 50 us: same rpm/s with finer units. 0 = no ramp.
inline uint8_t scale_acc(uint8_t acc, uint16_t units) {
  return acc ? uint8_t(256 - std::max(1L, std::lround((256.0 - acc) / units))) : 0;
}
// Whole speed units for F5: round, not ceil (ceil added +0.5 rpm and flipped N <-> N+1 at 1-4 rpm). No hysteresis:
// between two whole units the position correction alternates N and N+1 every F5, so the mean is right within ~0.1 s
// (sim 2026-12-15: a 0.65 hysteresis held each ~0.3 s, the square steps in the 0.5 s graphs of a slow J6).
inline uint16_t choose_speed(double speed, uint16_t max_speed) {
  return uint16_t(std::clamp(std::round(speed), 1.0, double(max_speed)));
}
inline std::vector<uint8_t> frame(uint8_t addr, uint8_t code,
                                  const std::vector<uint8_t> &data = {}) {
  std::vector<uint8_t> f{0xFA, addr, code};
  f.insert(f.end(), data.begin(), data.end());
  f.push_back(checksum(f.data(), f.size()));
  return f;
}
// Position mode 4 (F5): absolute axis, real-time updatable while running. speed 0 = stop.
inline std::vector<uint8_t> abs_axis(uint8_t addr, uint16_t speed, uint8_t acc, int32_t axis) {
  const auto a = uint32_t(axis);
  return frame(addr, 0xF5,
               {uint8_t(speed >> 8), uint8_t(speed), acc, uint8_t(a >> 24), uint8_t(a >> 16),
                uint8_t(a >> 8), uint8_t(a)});
}
inline size_t reply_len(uint8_t code) {
  return code == 0x31 ? 6 : code == 0x47 ? config_len : 1;
}
inline int64_t int48(const uint8_t *p) {
  int64_t v = 0;
  for (int i = 0; i < 6; ++i)
    v = (v << 8) | p[i];
  return v & (int64_t(1) << 47) ? v - (int64_t(1) << 48) : v;
}
// Finds FB addr code <data> chk in the received stream; skips noise and unrelated frames
// (e.g. late reports) the same way the Python tool does.
class Parser {
  std::vector<uint8_t> buf_;

public:
  void clear() { buf_.clear(); }
  void feed(const uint8_t *p, size_t n) {
    buf_.insert(buf_.end(), p, p + n);
    if (buf_.size() > 512)
      buf_.erase(buf_.begin(), buf_.end() - 256);
  }
  bool take(uint8_t addr, uint8_t code, std::vector<uint8_t> &data) {
    const size_t need = 4 + reply_len(code);
    for (size_t i = 0; i + need <= buf_.size(); ++i) {
      const uint8_t *f = &buf_[i];
      if (f[0] == 0xFB && f[1] == addr && f[2] == code &&
          checksum(f, need - 1) == f[need - 1]) {
        data.assign(f + 3, f + need - 1);
        buf_.erase(buf_.begin(), buf_.begin() + long(i + need));
        return true;
      }
    }
    return false;
  }
};
} // namespace ar4::mks
