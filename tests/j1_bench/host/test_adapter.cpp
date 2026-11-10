#include "stubs/Arduino.h"
#include <cassert>
#include <cstdio>
#include <string>
uint32_t fake_time = 0;
bool fake_limit = false, fake_estop = false;
FakeSerial Serial, Serial1;
#include "../ar4_j1_test/ar4_j1_test.ino"
void turn() {
  ++fake_time;
  loop();
}
int main() {
  setup();
  assert(Serial1.starts == 0);
  Serial.room = 0;
  Serial.input("arm\nmove_counts 1 123 5 4 100\n");
  for (int i = 0; i < 300; ++i)
    turn();
  assert(Serial1.tx.empty() && controller.token == 0 &&
         controller.log_drop > 0);
  Serial.connected = false;
  turn();
  Serial.input("arm\nmove_counts 1 123 5 4 100\n");
  Serial.connected = true;
  for (int i = 0; i < 50; ++i)
    turn();
  assert(controller.token == 0 && Serial1.tx.empty());
  Serial.room = 2048;
  Serial.tx.clear();
  display(fake_time);
  std::string monitor(Serial.tx.begin(), Serial.tx.end());
  assert(monitor.back() == '\n' &&
         monitor.find("velocity_valid=") != std::string::npos &&
         monitor.find("status_valid=") != std::string::npos);
  controller.plotter = true;
  Serial.tx.clear();
  display(fake_time);
  std::string plotter(Serial.tx.begin(), Serial.tx.end());
  assert(plotter.back() == '\n' && plotter.find("target_count:") == 0 &&
         plotter.find("\tvalid:") != std::string::npos &&
         plotter.find("command=") == std::string::npos);
  Serial.room = 0;
  // Exercise actual loop ordering with USB backpressure/RX flood and active
  // E-stop.
  auto c = bench_config();
  c.isolated_bus_verified = c.read_verified = c.motion_verified =
      c.mechanics_verified = c.f5_verified = c.stop_verified = true;
  c.address = 1;
  c.baud = 115200;
  c.firmware = "FAKE";
  c.reply_ms = 10;
  c.fresh_ms = 200;
  c.stop_ms = 400;
  c.dwell_ms = 20;
  c.quarantine_ms = 10;
  c.encoder_poll_ms = 5;
  c.status_poll_ms = 10;
  c.max_move_ms = 1000;
  c.tracking_dwell_ms = 100;
  c.minimum = -100;
  c.maximum = 100;
  c.max_delta_counts = 100;
  c.stable_counts = 1;
  c.tracking_error_units = 1000;
  c.max_speed = 10;
  c.max_acc = 5;
  c.stop_acc = 4;
  assert(c.motion());
  controller = ar4_j1::Supervisor(c);
  controller.connected = true;
  controller.state = ar4_j1::State::Moving;
  controller.move_at = fake_time;
  controller.move_ms = 500;
  for (int i = 0; i < 1000; ++i)
    Serial.rx.push_back('x');
  fake_estop = true;
  turn();
  assert(controller.fault == ar4_j1::Fault::Estop && controller.stop_sent);
  assert(Serial1.tx.size() == 11 && Serial1.tx[2] == 0xF5 &&
         Serial1.tx[3] == 0 && Serial1.tx[4] == 0);
  assert(Serial.rx.size() >= 968);
  assert(controller.token == 0);
  puts("PASS actual sketch inert UART/USB backpressure/reconnect RX "
       "discard/STOP-first RX flood");
}
