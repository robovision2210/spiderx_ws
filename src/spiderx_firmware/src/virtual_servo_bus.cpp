#include "spiderx_firmware/virtual_servo_bus.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace spiderx_firmware
{

VirtualServoBus::VirtualServoBus(std::vector<double> initial_servo_rad, VirtualServoModel model)
: position_(std::move(initial_servo_rad)), target_(position_), model_(model) {}

bool VirtualServoBus::open(std::string & error)
{
  if (!(model_.time_constant_s >= 0.0) || !(model_.max_speed_rad_s > 0.0) ||
    !(model_.resolution_rad >= 0.0))
  {
    error = "the virtual servo model is not valid";
    return false;
  }
  open_ = true;
  elapsed_s_ = 0.0;
  return true;
}

void VirtualServoBus::close() noexcept
{
  open_ = false;
  torque_ = false;
}

bool VirtualServoBus::set_torque(bool on, std::string & error)
{
  if (!open_) {
    error = "the virtual bus is closed";
    return false;
  }
  torque_ = on;
  return true;
}

bool VirtualServoBus::read(double period_s, std::vector<double> & servo_rad, std::string & error)
{
  if (!open_) {
    error = "the virtual bus is closed";
    return false;
  }
  const double dt = std::max(0.0, period_s);
  elapsed_s_ += dt;
  if (elapsed_s_ > model_.fail_after_s) {
    error = "injected fault: no servo answers";
    return false;
  }
  // Without torque a virtual servo keeps its position; a real leg would drop.
  if (torque_) {
    const double gain =
      model_.time_constant_s > 0.0 ? 1.0 - std::exp(-dt / model_.time_constant_s) : 1.0;
    const double cap = model_.max_speed_rad_s * dt;
    for (size_t i = 0; i < position_.size(); ++i) {
      if (static_cast<int>(i) != model_.stuck_servo) {
        position_[i] += std::clamp(gain * (target_[i] - position_[i]), -cap, cap);
      }
    }
  }
  servo_rad = position_;
  if (model_.resolution_rad > 0.0) {
    for (auto & p : servo_rad) {
      p = std::round(p / model_.resolution_rad) * model_.resolution_rad;
    }
  }
  return true;
}

bool VirtualServoBus::write(const std::vector<double> & servo_rad, std::string & error)
{
  if (!open_ || servo_rad.size() != target_.size()) {
    error = open_ ? "wrong number of servo targets" : "the virtual bus is closed";
    return false;
  }
  target_ = servo_rad;
  return true;
}

}  // namespace spiderx_firmware
