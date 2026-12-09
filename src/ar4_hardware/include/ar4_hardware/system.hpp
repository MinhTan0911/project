#pragma once
#include "conversion.hpp"
#include "mks_bus.hpp"
#include "mock_bus.hpp"
#include <atomic>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <hardware_interface/system_interface.hpp>
#include <mutex>
#include <std_msgs/msg/string.hpp>
#include <thread>

namespace ar4 {
struct Snapshot {
  std::array<double, joints> position{}, velocity{};
  std::array<uint32_t, joints> age{};
  std::array<uint16_t, joints> driver_fault{};
  std::array<bool, joints> valid{};
  uint32_t received{0};
  uint8_t limits{0};
  bool estop{false}, homed{false}, armed{false}, stopped{false};
  Fault fault{Fault::none};
  bool ready{false};
};
struct Command {
  std::array<double, joints> q{}, v{}; // joint rad, rad/s (JTC position + velocity commands)
  uint32_t created{0};
};
class System final : public hardware_interface::SystemInterface {
public:
  ~System() override;
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams &) override;
  hardware_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type read(const rclcpp::Time &,
                                       const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &,
                                        const rclcpp::Duration &) override;

private:
  void shutdown();
  void worker();
  void diagnostics();
  void fail(Fault reason) {
    Fault expected = Fault::none;
    host_reason_.compare_exchange_strong(expected, reason);
    host_fault_ = true;
    stop_ = true;
  }
  static uint32_t now_ms();
  std::array<hardware_interface::StateInterface::SharedPtr, joints> pos_, vel_;
  std::array<hardware_interface::CommandInterface::SharedPtr, joints> cmd_, vcmd_;
  std::vector<Conversion> conversion_;
  bool mks_{false};                       // backend: false = mock, true = real MKS bus
  std::string port_;
  std::array<MksJoint, joints> mks_joints_{};
  std::vector<size_t> home_order_;
  std::array<double, joints> lower_{}, upper_{};
  std::atomic<bool> run_{false}, active_{false}, stop_{false}, arm_{false},
      host_fault_{false};
  std::atomic<int> injection_{0};
  std::atomic<Fault> host_reason_{Fault::none};
  std::thread thread_;
  std::mutex snapshot_mutex_, command_mutex_;
  Snapshot snapshot_{};
  Command command_{};
  bool command_pending_{false};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr faults_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace ar4
