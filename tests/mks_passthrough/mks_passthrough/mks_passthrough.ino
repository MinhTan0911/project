// USB <-> RS485 byte passthrough + local safety for the MKS bus (decision 2026-11-10:
// PC holds the MKS codec, Teensy keeps local supervision). No IK, PID, planning or own motion.
// Wiring (user, 2026-11-10): RS485 module TXD -> pin 21 (RX5), RXD -> pin 20 (TX5), auto-direction.
//
// Trips (latched): E-stop pressed (pin 39, LOW); or, within MOTION_RECENT_MS of a forwarded
// motion frame, the USB port closes or no host byte arrives for HOST_TIMEOUT_MS (PC/ROS hung).
// An idle arm (the PC sends F5 only when the target changes) never trips on a normal close,
// because it is not yet known whether F7 holds or releases the shaft. On a trip it stops
// forwarding host bytes and sends F7 (emergency stop) to drivers 1..6, three times.
// Clears only when E-stop is released AND the host reopens the port (new DTR rising edge).
// Homing limit switches are on the MKS drivers (IN_1), not on this board.
#define MKS_BUS Serial5
constexpr uint32_t mks_baud = 115200;  // all six drivers read back UartBaud = 115200 on 2026-11-10
constexpr int ESTOP_PIN = 39;          // INPUT_PULLUP, pressed = LOW
constexpr uint32_t HOST_TIMEOUT_MS = 250, MOTION_RECENT_MS = 2000;
constexpr uint8_t NUM_DRIVERS = 6;

bool latched = false, dtr_prev = false;
uint32_t last_host_ms = 0, last_motion_ms = 0, estop_low_since = 0;
bool motionRecent(uint32_t now) { return last_motion_ms && now - last_motion_ms < MOTION_RECENT_MS; }
uint8_t scan[3];  // last host bytes, to spot "FA addr <motion code>"
uint8_t scan_n = 0;

bool isMotionCode(uint8_t c) {  // F4/F5/F6 run, FD/FE position modes, 91 go home
  return c == 0xF4 || c == 0xF5 || c == 0xF6 || c == 0xFD || c == 0xFE || c == 0x91;
}

void sendEmergencyStops() {
  MKS_BUS.flush();  // let any frame already forwarded finish
  delay(3);
  for (int round = 0; round < 3; ++round) {
    for (uint8_t addr = 1; addr <= NUM_DRIVERS; ++addr) {
      const uint8_t f[4] = {0xFA, addr, 0xF7, uint8_t(0xFA + addr + 0xF7)};
      MKS_BUS.write(f, sizeof f);
      MKS_BUS.flush();
      delay(5);  // room for the 5-byte reply before the next frame
    }
  }
}

void trip() {
  if (latched) return;
  latched = true;
  digitalWrite(LED_BUILTIN, HIGH);
  sendEmergencyStops();
}

void setup() {
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);  // USB CDC: the number is ignored
  MKS_BUS.begin(mks_baud, SERIAL_8N1);
}

void loop() {
  const uint32_t now = millis();

  // E-stop, 5 ms debounce.
  if (digitalRead(ESTOP_PIN) == LOW) {
    if (!estop_low_since) estop_low_since = now | 1;
    if (now - estop_low_since >= 5) trip();
  } else {
    estop_low_since = 0;
  }

  // Host connection: a closed port during motion trips; a new open clears a released latch.
  const bool dtr = Serial.dtr();
  if (!dtr && dtr_prev && motionRecent(now)) trip();
  if (dtr && !dtr_prev && latched && !estop_low_since) {
    latched = false;
    last_motion_ms = 0;
    digitalWrite(LED_BUILTIN, LOW);
  }
  dtr_prev = dtr;

  // Host -> bus. Forward each USB chunk with one write: MKS drops a frame if bytes inside it are delayed.
  uint8_t buf[64];
  int n = Serial.available();
  if (n > 0) {
    n = Serial.readBytes(reinterpret_cast<char*>(buf), min(n, int(sizeof buf)));
    last_host_ms = now;
    for (int i = 0; i < n; ++i) {  // watch for motion frames
      scan[scan_n < 3 ? scan_n++ : 2] = buf[i];
      if (scan_n == 3) {
        if (scan[0] == 0xFA && scan[1] <= NUM_DRIVERS && isMotionCode(scan[2])) last_motion_ms = now | 1;
        scan[0] = scan[1];
        scan[1] = scan[2];
      }
    }
    if (!latched) MKS_BUS.write(buf, n);  // latched: host bytes are dropped
  }
  if (motionRecent(now) && !latched && now - last_host_ms > HOST_TIMEOUT_MS) trip();

  // Bus -> host (driver replies, including F7 confirmations).
  n = MKS_BUS.available();
  if (n > 0) Serial.write(buf, MKS_BUS.readBytes(reinterpret_cast<char*>(buf), min(n, int(sizeof buf))));
}
