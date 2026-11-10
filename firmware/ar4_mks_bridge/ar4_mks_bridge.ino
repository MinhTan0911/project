#include <Arduino.h>
#include <Ar4Bridge.h>

// This build cannot drive MKS. No unverified MKS bytes, baud or encoder scale.
// Serial1 pins 0 RX / 1 TX are reserved for the auto-direction RS485 module.
// Serial1.begin() is deliberately absent until its actual protocol is verified.
constexpr uint8_t limit_pins[6] = {26, 27, 28, 32, 30, 31};
constexpr uint8_t estop_pin = 39;
ar4::UnverifiedBus bus;
ar4::Bridge bridge(bus); // homed=false; activate cannot reset or invent homing
ar4::Parser parser;
std::array<uint8_t, ar4::frame_size> tx{};
size_t tx_offset = ar4::frame_size;
uint32_t last_feedback = 0;

void setup() {
  Serial.begin(115200); // USB CDC nominal rate, unrelated to RS485 baud
  for (auto pin : limit_pins)
    pinMode(pin, INPUT_PULLDOWN);
  pinMode(estop_pin, INPUT_PULLUP);
}
void loop() {
  const uint32_t now = millis();
  uint8_t limits = 0;
  for (unsigned i = 0; i < 6; ++i)
    if (digitalRead(limit_pins[i]) == HIGH)
      limits |= 1u << i;
  bridge.inputs(limits, digitalRead(estop_pin) == LOW);
  bridge.tick(now);
  // Bounded receive work, fixed frame size, no
  // readString/readBytes/delay/flush. Process the next frame only when the
  // previous reply has drained.
  if (tx_offset == ar4::frame_size) {
    ar4::Frame request;
    for (unsigned budget = 0; budget < 128 && Serial.available(); ++budget) {
      if (parser.feed(uint8_t(Serial.read()), now, request)) {
        tx = ar4::encode(bridge.receive(request, now));
        tx_offset = 0;
        break;
      }
    }
  }
  if (tx_offset == ar4::frame_size && uint32_t(now - last_feedback) >= 10) {
    tx = ar4::encode(bridge.feedback(now));
    tx_offset = 0;
    last_feedback = now;
  }
  if (Serial && tx_offset < ar4::frame_size) {
    const size_t room = Serial.availableForWrite();
    const size_t remaining = ar4::frame_size - tx_offset;
    const size_t count = room < remaining ? room : remaining;
    if (count)
      tx_offset += Serial.write(tx.data() + tx_offset, count);
  }
}
