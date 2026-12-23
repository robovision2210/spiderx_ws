// ros2_control system for the 12 SpiderX leg servos: position commands, position and velocity
// states, the same interfaces as the Gazebo system. All safety behaviour is in ServoBridge.
//
// Restart rule: after every activation the servos hold the measured posture until a controller is
// STARTED. ros2_control (Humble) leaves a trajectory controller running when the hardware faults;
// without this rule, activating the hardware again would resume its old motion.
//
// The only bus in this build is the VIRTUAL one. Any other controller_type is refused.
#ifndef SPIDERX_FIRMWARE__SERVO_SYSTEM_HPP_
#define SPIDERX_FIRMWARE__SERVO_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "spiderx_firmware/servo_bridge.hpp"

namespace spiderx_firmware
{

class ServoSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void copy_state();

  std::unique_ptr<ServoBridge> bridge_;
  std::vector<double> position_, velocity_, command_;
  std::vector<bool> claimed_;  // a controller of this joint was started since the activation
};

}  // namespace spiderx_firmware

#endif  // SPIDERX_FIRMWARE__SERVO_SYSTEM_HPP_
