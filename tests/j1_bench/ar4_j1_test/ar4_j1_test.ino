#include "j1_config.hpp"
#include <Arduino.h>
#include <stdio.h>

ar4_j1::Supervisor controller(bench_config());
ar4_j1::Lines console;
uint32_t last_display = 0, last_loop = 0, maximum_loop_us = 0;
char events[8][64]{};
uint8_t event_head = 0, event_count = 0;

void event(const char *message) {
  snprintf(events[event_head], sizeof(events[0]), "%s", message);
  event_head = (event_head + 1) % 8;
  if (event_count < 8)
    ++event_count;
  else
    ++controller.log_drop;
}
void output(const char *message) {
  const size_t n = strlen(message);
  if (Serial && Serial.availableForWrite() >= int(n))
    Serial.write((const uint8_t *)message, n);
  else
    ++controller.log_drop;
}
void display(uint32_t now) {
  char line[1024];
  const bool valid = controller.fresh(controller.encoder, now);
  const int64_t error = controller.target - controller.encoder.value;
  const uint32_t remaining =
      controller.state == ar4_j1::State::Moving &&
              ar4_j1::elapsed(now, controller.move_at) < controller.move_ms
          ? controller.move_ms - ar4_j1::elapsed(now, controller.move_at)
          : 0;
  if (controller.plotter) {
    snprintf(line, sizeof(line),
             "target_count:%lld\tmeasured_count:%lld\terror_count:%lld\tvalid:%"
             "u\tfault:%u\tstop_confirmed:%u\n",
             (long long)controller.target, (long long)controller.encoder.value,
             (long long)error, valid, unsigned(controller.fault),
             controller.stop_confirmed);
  } else {
    snprintf(
        line, sizeof(line),
        "t_ms=%lu state=%u fault=%u command=%lu token=%lu target_count=%lld "
        "measured_count=%lld error_count=%lld age_ms=%lu valid=%u "
        "driver_status=%lld status_valid=%u enabled=%lld enabled_valid=%u "
        "protection=%lld protection_valid=%u shaft_error_51200=%lld "
        "shaft_error_valid=%u velocity_count_s=%.3f velocity_valid=%u LS26=%u "
        "EStop39=%u deadline_ms=%lu stop_requested=%u stop_ack_hint=%u "
        "stop_confirmed=%u checksum_bad=%lu timeout=%lu unmatched=%lu "
        "parser_reject=%lu log_drop=%lu loop_max_us=%lu\n",
        (unsigned long)now, unsigned(controller.state),
        unsigned(controller.fault), (unsigned long)controller.command_id,
        (unsigned long)controller.token, (long long)controller.target,
        (long long)controller.encoder.value, (long long)error,
        (unsigned long)ar4_j1::elapsed(now, controller.encoder.time), valid,
        (long long)controller.status.value,
        controller.fresh(controller.status, now),
        (long long)controller.enabled.value,
        controller.fresh(controller.enabled, now),
        (long long)controller.protection.value,
        controller.fresh(controller.protection, now),
        (long long)controller.shaft_error.value,
        controller.fresh(controller.shaft_error, now),
        controller.velocity_counts_s, controller.velocity_valid,
        controller.limit, controller.estop, (unsigned long)remaining,
        controller.stop_requested, controller.stop_ack,
        controller.stop_confirmed, (unsigned long)controller.decoder.bad,
        (unsigned long)controller.timeouts, (unsigned long)controller.unmatched,
        (unsigned long)console.rejected, (unsigned long)controller.log_drop,
        (unsigned long)maximum_loop_us);
  }
  output(line);
}
void setup() {
  pinMode(26, INPUT_PULLDOWN);
  pinMode(39, INPUT_PULLUP);
  Serial.begin(115200); // USB baud is a UI setting, not RS485 baud.
  if (controller.cfg.reads())
    Serial1.begin(controller.cfg.baud, SERIAL_8N1);
  event("boot; no command replay");
}
void loop() {
  const uint32_t now = millis(), us = micros();
  if (last_loop) {
    const uint32_t gap = us - last_loop;
    if (gap > maximum_loop_us)
      maximum_loop_us = gap;
  }
  last_loop = us;
  const bool usb = bool(Serial);
  controller.tick(now, usb, digitalRead(26) == HIGH, digitalRead(39) == LOW);
  static bool was_usb = false, discard_usb = false;
  if (usb != was_usb) {
    console.reset();
    discard_usb = usb;
    event(usb ? "USB connected; disarmed" : "USB lost; token invalidated");
    was_usb = usb;
  }
  // STOP dispatch precedes all RX/UI processing; only entire frames admitted.
  ar4_j1::Frame frame;
  if (controller.cfg.reads() &&
      controller.next(now, Serial1.availableForWrite(), frame))
    Serial1.write(frame.bytes, frame.size);
  for (unsigned i = 0; controller.cfg.reads() && i < 32 && Serial1.available();
       ++i)
    controller.receive(uint8_t(Serial1.read()), millis());
  for (unsigned i = 0; usb && i < 32 && Serial.available(); ++i) {
    const char byte = char(Serial.read());
    if (discard_usb)
      continue;
    ar4_j1::Command cmd;
    if (!console.feed(byte, cmd))
      continue;
    const bool accepted = controller.command(cmd, millis());
    char message[64];
    snprintf(message, sizeof(message), "command=%u accepted=%u token=%lu",
             unsigned(cmd.verb), accepted, (unsigned long)controller.token);
    event(message);
    if (!controller.plotter) {
      if (cmd.verb == ar4_j1::Verb::Help)
        output("help info status poll on|off format monitor|plotter arm "
               "move_counts token target rpm acc max_ms stop disarm enable "
               "disable clear_fault\n");
      if (cmd.verb == ar4_j1::Verb::Info) {
        char info[256];
        snprintf(info, sizeof(info),
                 "firmware=%s read_gate=%u motion_gate=%u address=%u baud=%lu "
                 "encoder_timestamp=reply_completion encoder_scale=unverified "
                 "state:0=READ_ONLY,1=DISARMED,2=ARMED,3=MOVING,4=STOPPING,5="
                 "FAULT\n",
                 controller.cfg.firmware, controller.cfg.reads(),
                 controller.cfg.motion(), controller.cfg.address,
                 (unsigned long)controller.cfg.baud);
        output(info);
      }
      if (cmd.verb == ar4_j1::Verb::Status)
        display(millis());
    }
  }
  if (discard_usb && !Serial.available())
    discard_usb = false;
  // One event per loop; fixed ring and nonblocking, lossy USB telemetry.
  if (!controller.plotter && event_count) {
    const uint8_t index = (event_head + 8 - event_count) % 8;
    char message[68];
    snprintf(message, sizeof(message), "%s\n", events[index]);
    output(message);
    --event_count;
  }
  if (controller.poll && ar4_j1::elapsed(now, last_display) >= 100) {
    last_display = now;
    display(now);
  }
}
