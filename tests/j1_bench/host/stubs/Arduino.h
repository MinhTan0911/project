#pragma once
#include <deque>
#include <stddef.h>
#include <stdint.h>
#include <vector>
constexpr int HIGH = 1, LOW = 0, INPUT_PULLDOWN = 2, INPUT_PULLUP = 3,
              SERIAL_8N1 = 4;
extern uint32_t fake_time;
extern bool fake_limit, fake_estop;
inline uint32_t millis() { return fake_time; }
inline uint32_t micros() { return fake_time * 1000; }
inline void pinMode(int, int) {}
inline int digitalRead(int pin) { return pin == 26 ? fake_limit : !fake_estop; }
struct FakeSerial {
  bool connected = true;
  int room = 2048;
  unsigned starts = 0;
  std::deque<char> rx;
  std::vector<uint8_t> tx;
  explicit operator bool() const { return connected; }
  void begin(uint32_t, int = 0) { ++starts; }
  int availableForWrite() const { return room; }
  int available() const { return rx.size(); }
  int read() {
    int b = uint8_t(rx.front());
    rx.pop_front();
    return b;
  }
  size_t write(const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; ++i)
      tx.push_back(p[i]);
    return n;
  }
  void input(const char *s) {
    while (*s)
      rx.push_back(*s++);
  }
};
extern FakeSerial Serial, Serial1;
