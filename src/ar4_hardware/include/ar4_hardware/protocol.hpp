#pragma once
#include <array>
#include <cstdint>
#include <cstring>

namespace ar4 {
// USB protocol only. These are NOT MKS RS485 bytes.
// Payload: 6 x 15 bytes per joint + 18 status bytes (0..107), then 6 x u32 sample times in us (108..131).
constexpr size_t joints = 6, payload_len = 132, frame_size = 16 + payload_len + 4;
enum class Type : uint8_t {
  hello = 1,
  arm = 2,
  setpoint = 3,
  stop = 4,
  feedback = 5,
  ack = 6,
  nack = 7
};
enum class Fault : uint8_t {
  none,
  session,
  sequence,
  expired,
  invalid,
  not_ready,
  limit,
  estop,
  stale,
  host_timeout,
  unverified,
  driver,
  following // |encoder - setpoint| above the joint's follow limit (stall, collision, overload)
};
inline uint32_t u32(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 |
         uint32_t(p[3]) << 24;
}
inline void put32(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; ++i)
    p[i] = uint8_t(v >> (8 * i));
}
inline void put_double(uint8_t *p, double d) {
  static_assert(sizeof(double) == 8, "USB uses binary64");
  uint64_t v;
  std::memcpy(&v, &d, 8);
  for (int i = 0; i < 8; ++i)
    p[i] = uint8_t(v >> (8 * i));
}
inline double get_double(const uint8_t *p) {
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i)
    v |= uint64_t(p[i]) << (8 * i);
  double d;
  std::memcpy(&d, &v, 8);
  return d;
}
inline uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xffffffffu;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int b = 0; b < 8; ++b)
      c = (c >> 1) ^ ((c & 1) ? 0xedb88320u : 0);
  }
  return ~c;
}
struct Frame {
  Type type{Type::hello};
  uint32_t session{0}, sequence{0}, deadline{0};
  std::array<uint8_t, payload_len> payload{};
};
inline std::array<uint8_t, frame_size> encode(const Frame &f) {
  std::array<uint8_t, frame_size> b{};
  b[0] = 0xa4;
  b[1] = 0x41;
  b[2] = 1;
  b[3] = uint8_t(f.type);
  put32(&b[4], f.session);
  put32(&b[8], f.sequence);
  put32(&b[12], f.deadline);
  std::memcpy(&b[16], f.payload.data(), payload_len);
  put32(&b[frame_size - 4], crc32(b.data(), frame_size - 4));
  return b;
}
class Parser {
  std::array<uint8_t, frame_size> buf_{};
  size_t used_{0};
  uint32_t last_{0};

public:
  uint32_t errors{0};
  bool feed(uint8_t b, uint32_t now, Frame &out) {
    if (used_ && uint32_t(now - last_) > 50) {
      used_ = 0;
      ++errors;
    }
    last_ = now;
    buf_[used_++] = b;
    while (used_ && (buf_[0] != 0xa4 || (used_ > 1 && buf_[1] != 0x41))) {
      std::memmove(buf_.data(), buf_.data() + 1, --used_);
    }
    if (used_ != frame_size)
      return false;
    if (buf_[2] != 1 || buf_[3] < 1 || buf_[3] > 7 ||
        u32(&buf_[frame_size - 4]) != crc32(buf_.data(), frame_size - 4)) {
      ++errors;
      std::memmove(buf_.data(), buf_.data() + 1, --used_);
      return false;
    }
    out.type = Type(buf_[3]);
    out.session = u32(&buf_[4]);
    out.sequence = u32(&buf_[8]);
    out.deadline = u32(&buf_[12]);
    std::memcpy(out.payload.data(), &buf_[16], payload_len);
    used_ = 0;
    return true;
  }
};
inline bool fresh(uint32_t now, uint32_t stamp, uint32_t max_age) {
  return uint32_t(now - stamp) <= max_age;
}
} // namespace ar4
