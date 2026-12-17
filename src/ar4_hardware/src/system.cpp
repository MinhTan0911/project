#include "ar4_hardware/system.hpp"
#include <chrono>
#include <pluginlib/class_list_macros.hpp>
#include <random>
#include "ar4_hardware/serial_port.hpp"
#include <unordered_map>

namespace ar4 {
using Callback = hardware_interface::CallbackReturn;
using Return = hardware_interface::return_type;
uint32_t System::now_ms() {
  return uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count());
}
System::~System() { shutdown(); }
void System::shutdown() {
  active_ = false;
  stop_ = true;
  run_ = false;
  if (thread_.joinable())
    thread_.join();
}
Callback
System::on_init(const hardware_interface::HardwareComponentInterfaceParams &p) {
  if (SystemInterface::on_init(p) != Callback::SUCCESS)
    return Callback::ERROR;
  const auto &hw = info_.hardware_parameters;
  const auto backend = hw.find("backend");
  if (backend == hw.end() || (backend->second != "mock" && backend->second != "mks")) {
    RCLCPP_ERROR(get_logger(), "hardware param backend must be mock or mks");
    return Callback::ERROR;
  }
  mks_ = backend->second == "mks";
  if (info_.joints.size() != joints)
    return Callback::ERROR;
  // Every value below is required; a missing/garbled one refuses to start (no defaults).
  auto num = [](const std::unordered_map<std::string, std::string> &m, const std::string &k,
                double &out) {
    const auto it = m.find(k);
    if (it == m.end())
      return false;
    try {
      size_t used = 0;
      out = std::stod(it->second, &used);
      return used == it->second.size() && std::isfinite(out);
    } catch (const std::exception &) {
      return false;
    }
  };
  if (mks_) {
    const auto port = hw.find("port"), order = hw.find("home_order");
    if (port == hw.end() || order == hw.end()) {
      RCLCPP_ERROR(get_logger(), "mks backend needs hardware params port and home_order");
      return Callback::ERROR;
    }
    port_ = port->second;
    for (char c : order->second)
      if (c >= '1' && c <= '6')
        home_order_.push_back(size_t(c - '1'));
    auto sorted = home_order_;
    std::sort(sorted.begin(), sorted.end());
    if (sorted.empty() || std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end() ||
        sorted.size() != order->second.size()) {
      RCLCPP_ERROR(get_logger(), "home_order must list joints 1..6 at most once each, e.g. 123456");
      return Callback::ERROR;
    }
  }
  for (size_t i = 0; i < joints; ++i) {
    const auto &j = info_.joints[i];
    if (j.name != "joint_" + std::to_string(i + 1) ||
        j.command_interfaces.size() != 2 ||
        j.command_interfaces[0].name != "position" ||
        j.command_interfaces[1].name != "velocity" ||
        j.state_interfaces.size() != 2 ||
        j.state_interfaces[0].name != "position" ||
        j.state_interfaces[1].name != "velocity")
      return Callback::ERROR;
    const auto &ci = j.command_interfaces[0];
    try {
      lower_[i] = std::stod(ci.min);
      upper_[i] = std::stod(ci.max);
    } catch (const std::exception &) {
      RCLCPP_ERROR(get_logger(), "%s: command interface needs numeric min/max", j.name.c_str());
      return Callback::ERROR;
    }
    if (!mks_) {
      // Synthetic mock table (not calibration): +/-3.6 rad covers J4 -199 deg and J6 +/-pi.
      conversion_.emplace_back(std::vector<double>{-3.6, 3.6},
                               std::vector<double>{-3600, 3600});
      continue;
    }
    double addr, ratio, home_deg, sign, max_rpm, acc, timeout_s, zero_rpm, follow_deg;
    if (!num(j.parameters, "addr", addr) || !num(j.parameters, "ratio", ratio) ||
        !num(j.parameters, "home_deg", home_deg) || !num(j.parameters, "sign", sign) ||
        !num(j.parameters, "max_rpm", max_rpm) || !num(j.parameters, "acc", acc) ||
        !num(j.parameters, "home_timeout_s", timeout_s) ||
        !num(j.parameters, "zero_rpm", zero_rpm) || !num(j.parameters, "follow_deg", follow_deg) ||
        follow_deg < 0.5 || follow_deg > 45 || addr < 1 || addr > 255 || ratio <= 0 ||
        (sign != 0 && std::abs(sign) != 1) || max_rpm < 1 || max_rpm > 3000 || acc < 0 ||
        acc > 255 || timeout_s <= 0 || zero_rpm < 1 || zero_rpm > 3000 || home_deg == 0) {
      RCLCPP_ERROR(get_logger(), "%s: mks joint params addr ratio home_deg sign max_rpm acc "
                                 "home_timeout_s zero_rpm follow_deg missing or out of range",
                   j.name.c_str());
      return Callback::ERROR;
    }
    mks_joints_[i] = {uint8_t(addr), ratio, home_deg * M_PI / 180.0, int(sign),
                      uint16_t(max_rpm), uint8_t(acc), uint32_t(timeout_s * 1000),
                      uint16_t(zero_rpm), follow_deg * M_PI / 180.0,
                      mks_ && std::find(home_order_.begin(), home_order_.end(), i) == home_order_.end()};
    if (mks_joints_[i].skip)
      RCLCPP_WARN(get_logger(), "%s not in home_order: SKIPPED (no motor, reported at 0, follows commands)",
                  j.name.c_str());
  }
  return Callback::SUCCESS;
}
Callback System::on_configure(const rclcpp_lifecycle::State &) {
  shutdown();
  host_fault_ = false;
  host_reason_ = Fault::none;
  stop_ = false;
  arm_ = false;
  injection_ = 0;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_ = {};
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_pending_ = false;
    command_ = {};
  }
  for (size_t i = 0; i < joints; ++i) {
    const auto n = info_.joints[i].name;
    pos_[i] = get_state_interface_handle(n + "/position");
    vel_[i] = get_state_interface_handle(n + "/velocity");
    cmd_[i] = get_command_interface_handle(n + "/position");
    vcmd_[i] = get_command_interface_handle(n + "/velocity");
  }
  diag_ = get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10);
  if (!mks_)
    faults_ = get_node()->create_subscription<std_msgs::msg::String>(
      "~/mock_fault", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        int v = 0;
        if (m->data == "usb_disconnect")
          v = 1;
        else if (m->data == "driver_3_timeout")
          v = 2;
        else if (m->data == "restart")
          v = 3;
        else if (m->data == "estop")
          v = 4;
        else if (m->data == "limit_2")
          v = 5;
        else if (m->data == "reconnect")
          v = 6;
        else if (m->data == "bus_down")
          v = 7;
        if (v)
          injection_ = v;
      });
  timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(100),
                                         [this] { diagnostics(); });
  run_ = true;
  thread_ = std::thread(&System::worker, this);
  // Lifecycle callback may wait (MKS: homing, minutes); read/write never wait for serial
  // or a lock.
  uint32_t budget_ms = 500;
  for (const auto &j : mks_joints_)
    budget_ms += mks_ && !j.skip ? j.home_timeout_ms + 60000 : 0;
  for (uint32_t waited = 0; waited < budget_ms && !host_fault_; waited += 5) {
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      if (snapshot_.ready)
        return Callback::SUCCESS;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  shutdown();
  return Callback::ERROR;
}
Callback System::on_activate(const rclcpp_lifecycle::State &) {
  Snapshot s;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    s = snapshot_;
  }
  if (host_fault_ || !s.ready || s.fault != Fault::none || !s.homed ||
      s.estop || s.limits || !fresh(now_ms(), s.received, 100))
    return Callback::ERROR;
  for (size_t i = 0; i < joints; ++i) {
    set_command(cmd_[i], s.position[i], true);
    set_command(vcmd_[i], 0.0, true);
    set_state(pos_[i], s.position[i], true);
    set_state(vel_[i], s.velocity[i], true);
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = {s.position, {}, now_ms()};
    command_pending_ = true;
  }
  arm_ = true;
  for (int i = 0; i < 40; ++i) {
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      if (snapshot_.armed) {
        active_ = true;
        return Callback::SUCCESS;
      }
    }
    if (host_fault_)
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  stop_ = true;
  return Callback::ERROR;
}
Callback System::on_deactivate(const rclcpp_lifecycle::State &) {
  active_ = false;
  stop_ = true;
  return Callback::SUCCESS;
}
Callback System::on_cleanup(const rclcpp_lifecycle::State &) {
  shutdown();
  timer_.reset();
  faults_.reset();
  return Callback::SUCCESS;
}
Callback System::on_shutdown(const rclcpp_lifecycle::State &) {
  shutdown();
  timer_.reset();
  faults_.reset();
  return Callback::SUCCESS;
}
Callback System::on_error(const rclcpp_lifecycle::State &) {
  active_ = false;
  host_fault_ = true;
  stop_ = true;
  return Callback::SUCCESS;
}
Return System::read(const rclcpp::Time &, const rclcpp::Duration &) {
  if (host_fault_)
    return Return::ERROR;
  std::unique_lock<std::mutex> lock(snapshot_mutex_, std::try_to_lock);
  if (!lock.owns_lock())
    return Return::OK;
  if (!snapshot_.ready || snapshot_.fault != Fault::none ||
      !fresh(now_ms(), snapshot_.received, 100)) {
    fail(Fault::stale);
    return Return::ERROR;
  }
  for (size_t i = 0; i < joints; ++i) {
    if (!set_state(pos_[i], snapshot_.position[i], false) ||
        !set_state(vel_[i], snapshot_.velocity[i], false))
      return Return::OK;
  }
  return Return::OK;
}
Return System::write(const rclcpp::Time &, const rclcpp::Duration &) {
  if (host_fault_)
    return Return::ERROR;
  if (!active_)
    return Return::OK;
  Command c;
  c.created = now_ms();
  for (size_t i = 0; i < joints; ++i) {
    if (!get_command(cmd_[i], c.q[i], false) || !get_command(vcmd_[i], c.v[i], false))
      return Return::OK;
    if (!std::isfinite(c.q[i]) || c.q[i] < lower_[i] - 0.01 || c.q[i] > upper_[i] + 0.01 ||
        !std::isfinite(c.v[i])) {
      fail(Fault::invalid);
      return Return::ERROR;
    }
  }
  std::unique_lock<std::mutex> lock(command_mutex_, std::try_to_lock);
  if (lock.owns_lock()) {
    command_ = c;
    command_pending_ = true;
  } // one latest-value slot
  return Return::OK;
}
void System::worker() {
  std::unique_ptr<MockBus> mock;
  std::unique_ptr<SerialPort> port;
  std::unique_ptr<MksBus> mks;
  Bus *bus = nullptr;
  if (!mks_) {
    // Nonzero synthetic startup makes accidental zero-on-activate observable.
    mock = std::make_unique<MockBus>(std::array<double, joints>{100, -100, 200, -200, 150, -150});
    bus = mock.get();
  } else {
    try {
      port = std::make_unique<SerialPort>(port_);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "MKS: %s", e.what());
      fail(Fault::driver);
      return;
    }
    mks = std::make_unique<MksBus>(*port, mks_joints_);
    const auto &params = info_.hardware_parameters;
    const auto stream = params.find("stream"); // serial (default, Respond on) | pipelined (Respond off after homing)
    if (stream != params.end() && stream->second != "serial" && stream->second != "pipelined") {
      RCLCPP_ERROR(get_logger(), "hardware param stream must be serial or pipelined");
      fail(Fault::driver);
      return;
    }
    mks->set_pipelined(stream != params.end() && stream->second == "pipelined");
    std::string why = mks->check_config();
    if (why.empty())
      why = mks->home(home_order_, [this] { return run_.load(); },
                      [this](const std::string &m) { RCLCPP_INFO(get_logger(), "MKS %s", m.c_str()); });
    if (!why.empty()) {
      RCLCPP_ERROR(get_logger(), "MKS: %s", why.c_str());
      fail(Fault::driver);
      return;
    }
    conversion_.clear();
    for (size_t i = 0; i < joints; ++i) { // axis = sign * (q - home) * counts/rad
      const auto &j = mks_joints_[i];
      const double k = mks->sign(i) * j.counts_per_rad();
      const double lo = lower_[i] - 0.2, hi = upper_[i] + 0.2;
      conversion_.emplace_back(std::vector<double>{lo, hi},
                               std::vector<double>{k * (lo - j.home_rad), k * (hi - j.home_rad)});
    }
    bus = mks.get();
  }
  auto bridge = std::make_unique<Bridge>(*bus, true);
  Parser device_parser, host_parser;
  std::random_device rd;
  const uint32_t session = rd() | 1u;
  uint32_t seq = 0, rx_seq = 0;
  uint32_t device_time = 0, last_feedback = 0, last_rx = now_ms();
  const uint32_t start = now_ms();
  std::array<Sample, joints> previous{};
  std::array<double, joints> velocities{};
  bool connected = true;
  bool known_session = false;
  bool reported = false;
  std::array<uint32_t, joints> seen_misses{};
  uint32_t last_miss_log = 0, worst_reply = 0, worst_wait = 0;
  unsigned stop_attempts = 0;
  uint32_t expected_ack = 0;
  auto consume = [&](const Frame &f) {
    if (f.session != session) {
      fail(Fault::session);
      return;
    }
    if (f.type == Type::ack || f.type == Type::nack) {
      if (f.sequence != expected_ack) {
        fail(Fault::sequence);
        return;
      }
      if (f.type == Type::nack)
        fail(Fault(f.payload[0]));
      return;
    }
    if (f.type != Type::feedback)
      return;
    if (f.sequence <= rx_seq) {
      fail(Fault::sequence);
      return;
    }
    rx_seq = f.sequence;
    device_time = f.deadline;
    known_session = true;
    last_rx = now_ms();
    Snapshot s;
    s.received = last_rx;
    s.ready = true;
    s.limits = f.payload[90];
    s.estop = f.payload[91];
    s.homed = f.payload[92];
    s.armed = f.payload[93];
    s.fault = Fault(f.payload[94]);
    s.stopped = f.payload[95];
    for (size_t i = 0; i < joints; ++i) {
      const auto p = &f.payload[15 * i];
      Sample current{get_double(p), u32(p + 8), uint16_t(p[12] | uint16_t(p[13]) << 8), p[14] != 0,
                     u32(&f.payload[us_stamp_offset + 4 * i])};
      s.age[i] = uint32_t(device_time - current.stamp);
      s.driver_fault[i] = current.fault;
      s.valid[i] = current.valid && !current.fault && s.age[i] <= sample_fresh_ms &&
                   std::isfinite(current.encoder);
      if (!current.valid || current.fault || s.age[i] > sample_fresh_ms ||
          !std::isfinite(current.encoder)) {
        s.ready = false;
        continue;
      }
      try {
        s.position[i] = conversion_[i].joint(current.encoder);
        // us stamps when both samples carry them (MKS); ms otherwise (mock)
        const bool us = current.stamp_us != 0 && previous[i].stamp_us != 0;
        const double dt = us ? uint32_t(current.stamp_us - previous[i].stamp_us) * 1e-6
                             : uint32_t(current.stamp - previous[i].stamp) * 1e-3;
        if (previous[i].valid && dt > 0)
          velocities[i] = (s.position[i] - conversion_[i].joint(previous[i].encoder)) / dt;
        s.velocity[i] = velocities[i];
        previous[i] = current;
      } catch (const std::exception &) {
        s.ready = false;
        s.fault = Fault::invalid;
      }
    }
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      snapshot_ = s;
    }
    if (s.fault != Fault::none)
      fail(s.fault);
    else if (active_ && (!s.ready || !s.armed))
      fail(Fault::not_ready);
  };
  auto host_receive = [&](const Frame &f) {
    if (!connected)
      return;
    auto bytes = encode(f);
    Frame decoded;
    for (auto b : bytes)
      if (host_parser.feed(b, now_ms(), decoded))
        consume(decoded);
  };
  auto send = [&](Frame f) {
    if (!connected)
      return;
    f.session = session;
    f.sequence = f.type == Type::hello ? 0 : ++seq;
    if (seq == 0 && f.type != Type::hello) {
      host_fault_ = true;
      return;
    }
    expected_ack = f.sequence;
    auto bytes = encode(f);
    Frame decoded;
    for (auto b : bytes)
      if (device_parser.feed(b, now_ms(), decoded))
        host_receive(bridge->receive(decoded, uint32_t(now_ms() - start)));
  };
  Frame hello;
  hello.type = Type::hello;
  send(hello);
  while (run_) {
    const uint32_t now = now_ms(), device_now = now - start;
    switch (mock ? injection_.exchange(0) : 0) {
    case 1:
      connected = false;
      break;
    case 2:
      mock->missing_driver = 2;
      break;
    case 3:
      bus->stop();
      bridge = std::make_unique<Bridge>(*bus, true);
      known_session = false;
      break;
    case 4:
      bridge->inputs(0, true);
      break;
    case 5:
      bridge->inputs(2, false);
      break;
    case 6:
      connected = true;
      stop_attempts = 0;
      fail(Fault::session);
      break;
    case 7:
      mock->bus_down = true;
      break;
    default:
      break;
    }
    bridge->tick(device_now);
    if ((stop_.exchange(false) || host_fault_) && stop_attempts < 2) {
      ++stop_attempts;
      Frame f;
      f.type = Type::stop;
      send(f);
      arm_ = false;
    }
    if (arm_.exchange(false) && !host_fault_ && known_session) {
      stop_attempts = 0;
      Frame f;
      f.type = Type::arm;
      f.deadline = device_time + 80;
      send(f);
    }
    Command c;
    bool pending = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (command_pending_) {
        c = command_;
        pending = true;
        command_pending_ = false;
      }
    }
    if (pending && !host_fault_ && known_session && bridge->armed()) {
      if (!fresh(now_ms(), c.created, 50)) {
        fail(Fault::expired);
      } else {
        Frame f;
        f.type = Type::setpoint;
        // Deadline refers to the last device clock sample, never to receive
        // time.
        f.deadline = device_time + 80;
        for (size_t i = 0; i < joints; ++i) {
          put_double(&f.payload[i * 8], conversion_[i].motor(c.q[i]));
          put_double(&f.payload[48 + i * 8], conversion_[i].rate(c.q[i]) * c.v[i]);
        }
        send(f);
      }
    }
    if (uint32_t(now - last_feedback) >= 10) {
      last_feedback = now;
      host_receive(bridge->feedback(device_now));
    }
    if (!fresh(now_ms(), last_rx, 100)) {
      fail(Fault::stale);
    }
    const bool log_misses = uint32_t(now - last_miss_log) >= 1000; // at most once a second: a dead driver
    if (log_misses)                                                  // times out every 10 ms
      last_miss_log = now;
    if (mks && log_misses && (mks->worst_reply_ms() > worst_reply || mks->worst_wait_ms() > worst_wait)) {
      worst_reply = mks->worst_reply_ms(); // first attempt: sizes stream_timeout_ms
      worst_wait = mks->worst_wait_ms();
      RCLCPP_INFO(get_logger(), "MKS slowest reply so far: %u ms first attempt (timeout %u), %u ms incl. retries",
                  unsigned(worst_reply), unsigned(MksBus::stream_timeout_ms), unsigned(mks->worst_wait_ms()));
    }
    for (size_t i = 0; mks && log_misses && i < joints; ++i) // RS485 health: lost replies per axis
      if (mks->misses(i) != seen_misses[i]) {
        RCLCPP_WARN(get_logger(), "MKS J%zu: %u reply(s) lost or later than %u ms (%u so far)", i + 1,
                    unsigned(mks->misses(i) - seen_misses[i]), unsigned(MksBus::stream_timeout_ms),
                    unsigned(mks->misses(i)));
        seen_misses[i] = mks->misses(i);
      }
    if (host_fault_ && !reported) {
      reported = true;
      RCLCPP_ERROR(get_logger(), "%s worker latched fault %u", mks_ ? "MKS" : "Mock",
                   unsigned(host_reason_.load()));
      for (size_t i = 0; mks && i < joints; ++i) { // which axis tripped it (stale hides driver/following)
        const auto s = mks->sample(i);
        RCLCPP_ERROR(get_logger(), "  J%zu valid %d fault %u age %u ms encoder %.0f target %.0f", i + 1,
                     int(s.valid), unsigned(s.fault), unsigned(uint32_t(now_ms() - start - s.stamp)), s.encoder,
                     mks->target(i));
      }
    }
    // 200 us, not 1 ms: a 1 ms sleep let the reply parse lag 1-2 ms (jitter on a ~40 ms sample gap).
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }
  Frame stop;
  stop.type = Type::stop;
  send(stop);
  // run_ is false (cleanup/shutdown/Ctrl-C): the stop above only flags MksBus. Send the speed-0 F5 round
  // before the port closes, else the drivers run on to the last streamed target (command + lead).
  if (mks && mks->homed()) {
    if (!mks->stopped())
      mks->stop();
    for (const uint32_t t0 = now_ms(); !mks->stopped() && uint32_t(now_ms() - t0) < 500;) {
      mks->tick(uint32_t(now_ms() - start));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (!mks->stopped())
      RCLCPP_ERROR(get_logger(), "MKS: stop not confirmed before closing the port");
  }
}
void System::diagnostics() {
  Snapshot s;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    s = snapshot_;
  }
  Command c;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    c = command_;
  }
  diagnostic_msgs::msg::DiagnosticArray out;
  out.header.stamp = get_node()->now();
  for (size_t i = 0; i < joints; ++i) {
    diagnostic_msgs::msg::DiagnosticStatus d;
    d.name = std::string(mks_ ? "ar4/mks/joint_" : "ar4/mock/joint_") + std::to_string(i + 1);
    d.hardware_id = mks_ ? "MKS_RS485" : "SIMULATED_MKS";
    d.level = (host_fault_ || !s.ready || s.fault != Fault::none) ? 2 : 0;
    d.message = d.level ? "FAULT: explicit cleanup/configure required"
                        : mks_ ? "MKS measured feedback" : "MOCK measured feedback";
    auto add = [&](const std::string &k, const std::string &v) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = k;
      kv.value = v;
      d.values.push_back(kv);
    };
    add("position_rad", std::to_string(s.position[i]));
    add("tracking_error_rad", std::to_string(c.q[i] - s.position[i]));
    add("feedback_age_ms",
        std::to_string(s.age[i] + uint32_t(now_ms() - s.received)));
    add("driver_fault", std::to_string(s.driver_fault[i]));
    add("valid",
        std::to_string(s.valid[i] && fresh(now_ms(), s.received, 100)));
    add("limit", std::to_string((s.limits >> i) & 1));
    add("estop", std::to_string(s.estop));
    add("host_fault", std::to_string(unsigned(host_reason_.load())));
    add("bridge_fault", std::to_string(uint8_t(s.fault)));
    add("armed",
        fresh(now_ms(), s.received, 100) ? std::to_string(s.armed) : "unknown");
    add("stop_confirmed",
        std::to_string(s.stopped && fresh(now_ms(), s.received, 100)));
    out.status.push_back(d);
  }
  diag_->publish(out);
}
} // namespace ar4
PLUGINLIB_EXPORT_CLASS(ar4::System, hardware_interface::SystemInterface)
