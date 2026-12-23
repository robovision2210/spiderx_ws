#include "spiderx_firmware/servo_system.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "spiderx_firmware/virtual_servo_bus.hpp"

namespace spiderx_firmware
{
namespace
{

using Parameters = std::unordered_map<std::string, std::string>;

rclcpp::Logger logger() {return rclcpp::get_logger("spiderx_servo_system");}

// Strict: a missing value, an unfilled template value (null) or trailing text is refused.
double number(const Parameters & parameters, const std::string & key, const std::string & where)
{
  const auto it = parameters.find(key);
  if (it == parameters.end() || it->second.empty() || it->second == "None" ||
    it->second == "null")
  {
    throw std::invalid_argument(where + ": " + key + " is not filled in");
  }
  try {
    size_t used = 0;
    const double v = std::stod(it->second, &used);
    if (used == it->second.size() && std::isfinite(v)) {
      return v;
    }
  } catch (const std::exception &) {
  }
  throw std::invalid_argument(where + ": " + key + " '" + it->second + "' is not a number");
}

int integer(const Parameters & parameters, const std::string & key, const std::string & where)
{
  const double v = number(parameters, key, where);
  if (v != std::floor(v) || std::abs(v) > 1e6) {
    throw std::invalid_argument(where + ": " + key + " must be a whole number");
  }
  return static_cast<int>(v);
}

void check_interfaces(const hardware_interface::ComponentInfo & joint)
{
  const auto & c = joint.command_interfaces;
  const auto & s = joint.state_interfaces;
  if (c.size() != 1 || c[0].name != hardware_interface::HW_IF_POSITION || s.size() != 2 ||
    s[0].name != hardware_interface::HW_IF_POSITION ||
    s[1].name != hardware_interface::HW_IF_VELOCITY)
  {
    throw std::invalid_argument(
            joint.name + ": needs one position command and position + velocity states");
  }
}

}  // namespace

ServoSystem::CallbackReturn ServoSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    const auto & hw = info_.hardware_parameters;
    const auto type = hw.find("controller_type");
    const std::string name = type == hw.end() ? "" : type->second;
    if (name != "virtual") {
      throw std::invalid_argument(
              "controller_type '" + name + "' has no driver in this build; only 'virtual' exists "
              "(docs/SPIDERX_SERVO_BRIDGE.md)");
    }
    std::vector<JointConfig> joints;
    std::vector<double> initial;
    for (const auto & j : info_.joints) {
      check_interfaces(j);
      JointConfig c;
      c.name = j.name;
      c.servo_id = integer(j.parameters, "servo_id", j.name);
      c.direction_sign = integer(j.parameters, "direction_sign", j.name);
      c.zero_offset_rad = number(j.parameters, "zero_offset_rad", j.name);
      c.lower_rad = number(j.parameters, "soft_lower", j.name);
      c.upper_rad = number(j.parameters, "soft_upper", j.name);
      c.max_velocity_rad_s = number(j.parameters, "max_velocity_rad_s", j.name);
      joints.push_back(c);
      initial.push_back(c.to_servo(0.0));  // virtual servos start in the CAD zero pose
    }
    const BridgeConfig config;
    const std::string problem = ServoBridge::check(joints, config);
    if (!problem.empty()) {
      throw std::invalid_argument(problem);
    }
    VirtualServoModel model;
    model.time_constant_s = number(hw, "virtual_time_constant_s", "virtual_servo");
    model.max_speed_rad_s = number(hw, "virtual_max_speed_rad_s", "virtual_servo");
    model.resolution_rad = number(hw, "virtual_resolution_rad", "virtual_servo");
    if (hw.count("virtual_fail_after_s") && !hw.at("virtual_fail_after_s").empty()) {
      model.fail_after_s = number(hw, "virtual_fail_after_s", "virtual_servo");
    }
    position_.assign(joints.size(), 0.0);
    velocity_.assign(joints.size(), 0.0);
    command_.assign(joints.size(), 0.0);
    claimed_.assign(joints.size(), false);
    bridge_ = std::make_unique<ServoBridge>(
      joints, config, std::make_unique<VirtualServoBus>(initial, model));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger(), "REFUSED: %s", e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_WARN(logger(), "VIRTUAL servos: no device is opened and nothing physical moves");
  return CallbackReturn::SUCCESS;
}

ServoSystem::CallbackReturn ServoSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (!bridge_->open()) {
    RCLCPP_ERROR(logger(), "Not configured: %s", bridge_->error().c_str());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

ServoSystem::CallbackReturn ServoSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!bridge_->activate()) {
    RCLCPP_ERROR(logger(), "Not activated: %s", bridge_->error().c_str());
    return CallbackReturn::ERROR;
  }
  copy_state();
  command_ = position_;
  claimed_.assign(claimed_.size(), false);
  RCLCPP_INFO(logger(), "Active: holding the measured posture until a controller is started");
  return CallbackReturn::SUCCESS;
}

ServoSystem::CallbackReturn ServoSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(
    logger(), "Torque off; %lu commands were cut at a soft limit, %lu targets were slowed down",
    static_cast<unsigned long>(bridge_->limited()),        // NOLINT(runtime/int)
    static_cast<unsigned long>(bridge_->rate_limited()));  // NOLINT(runtime/int)
  bridge_->deactivate();
  if (bridge_->state() != ServoBridge::State::INACTIVE) {
    RCLCPP_FATAL(logger(), "%s", bridge_->error().c_str());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

ServoSystem::CallbackReturn ServoSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  bridge_->close();
  return CallbackReturn::SUCCESS;
}

ServoSystem::CallbackReturn ServoSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  if (bridge_) {
    bridge_->close();
  }
  return CallbackReturn::SUCCESS;
}

ServoSystem::CallbackReturn ServoSystem::on_error(const rclcpp_lifecycle::State &)
{
  if (bridge_) {
    bridge_->close();  // torque off again, in case the first attempt did not get through
  }
  RCLCPP_ERROR(logger(), "Stopped after a fault. Find the cause, then configure and activate again");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ServoSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & name = info_.joints[i].name;
    out.emplace_back(name, hardware_interface::HW_IF_POSITION, &position_[i]);
    out.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &velocity_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> ServoSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &command_[i]);
  }
  return out;
}

hardware_interface::return_type ServoSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const std::string key = info_.joints[i].name + "/" + hardware_interface::HW_IF_POSITION;
    const auto has = [&key](const std::vector<std::string> & keys) {
        return std::find(keys.begin(), keys.end(), key) != keys.end();
      };
    if (has(stop_interfaces)) {
      claimed_[i] = false;
    }
    if (has(start_interfaces)) {
      claimed_[i] = true;
      command_[i] = bridge_->targets()[i];  // nothing left over from an earlier controller
    }
  }
  return hardware_interface::return_type::OK;
}

void ServoSystem::copy_state()
{
  // Element by element: the exported interfaces point into these vectors.
  for (size_t i = 0; i < position_.size(); ++i) {
    position_[i] = bridge_->positions()[i];
    velocity_[i] = bridge_->velocities()[i];
  }
}

hardware_interface::return_type ServoSystem::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!bridge_->read(period.seconds())) {
    RCLCPP_FATAL(logger(), "FAULT, torque off: %s", bridge_->error().c_str());
    return hardware_interface::return_type::ERROR;
  }
  copy_state();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ServoSystem::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  for (size_t i = 0; i < command_.size(); ++i) {
    if (!claimed_[i]) {
      command_[i] = bridge_->targets()[i];
    }
  }
  if (!bridge_->write(period.seconds(), command_)) {
    RCLCPP_FATAL(logger(), "FAULT, torque off: %s", bridge_->error().c_str());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace spiderx_firmware

PLUGINLIB_EXPORT_CLASS(spiderx_firmware::ServoSystem, hardware_interface::SystemInterface)
