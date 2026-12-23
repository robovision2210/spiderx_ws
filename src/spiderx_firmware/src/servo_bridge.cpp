#include "spiderx_firmware/servo_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

namespace spiderx_firmware
{

ServoBridge::ServoBridge(
  std::vector<JointConfig> joints, BridgeConfig config, std::unique_ptr<ServoBus> bus)
: joints_(std::move(joints)), config_(config), bus_(std::move(bus)),
  position_(joints_.size(), 0.0), velocity_(joints_.size(), 0.0), target_(joints_.size(), 0.0),
  servo_(joints_.size(), 0.0), following_s_(joints_.size(), 0.0) {}

ServoBridge::~ServoBridge() {close();}

std::string ServoBridge::check(
  const std::vector<JointConfig> & joints, const BridgeConfig & config)
{
  if (joints.empty()) {
    return "no joints are configured";
  }
  std::set<std::string> names;
  std::set<int> ids;
  for (const auto & j : joints) {
    if (j.name.empty() || !names.insert(j.name).second) {
      return "joint name '" + j.name + "' is empty or used twice";
    }
    if (j.servo_id < 0 || !ids.insert(j.servo_id).second) {
      return j.name + ": servo_id " + std::to_string(j.servo_id) + " is negative or used twice";
    }
    if (j.direction_sign != 1 && j.direction_sign != -1) {
      return j.name + ": direction_sign must be +1 or -1";
    }
    if (!std::isfinite(j.zero_offset_rad)) {
      return j.name + ": zero_offset_rad must be finite";
    }
    if (!std::isfinite(j.lower_rad) || !std::isfinite(j.upper_rad) || j.lower_rad >= j.upper_rad) {
      return j.name + ": the soft limits are not a valid range";
    }
    if (!std::isfinite(j.max_velocity_rad_s) || j.max_velocity_rad_s <= 0.0) {
      return j.name + ": max_velocity_rad_s must be greater than 0";
    }
  }
  for (const double v : {config.plausible_margin_rad, config.max_following_error_rad,
      config.following_error_time_s, config.max_period_s, config.velocity_filter_s})
  {
    if (!std::isfinite(v) || v < 0.0) {
      return "a safety setting is negative or not finite";
    }
  }
  if (config.max_following_error_rad <= 0.0 || config.max_period_s <= 0.0 ||
    config.max_bus_errors < 1)
  {
    return "max_following_error_rad, max_period_s and max_bus_errors must be greater than 0";
  }
  return "";
}

bool ServoBridge::torque_off()
{
  std::string error;
  if (bus_->set_torque(false, error)) {
    return true;
  }
  error_ += (error_.empty() ? "" : "; ") + std::string("TORQUE-OFF FAILED (") + error +
    "): cut the servo power";
  return false;
}

bool ServoBridge::fail(const std::string & reason)
{
  error_ = reason;
  torque_off();
  std::fill(velocity_.begin(), velocity_.end(), 0.0);
  state_ = State::FAULT;
  return false;
}

bool ServoBridge::bus_error(int & count, const std::string & what, const std::string & error)
{
  if (++count >= config_.max_bus_errors) {
    return fail(what + " failed " + std::to_string(count) + " times in a row: " + error);
  }
  return true;  // the last measured posture stays valid for this short time
}

std::string ServoBridge::implausible() const
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto & j = joints_[i];
    if (!std::isfinite(position_[i]) ||
      position_[i] < j.lower_rad - config_.plausible_margin_rad ||
      position_[i] > j.upper_rad + config_.plausible_margin_rad)
    {
      return j.name + " reads " + std::to_string(position_[i]) + " rad, outside its range [" +
             std::to_string(j.lower_rad) + ", " + std::to_string(j.upper_rad) +
             "]: check servo_id, direction_sign and zero_offset_rad";
    }
  }
  return "";
}

bool ServoBridge::open()
{
  if (state_ != State::CLOSED) {
    error_ = "the bridge is already open";
    return false;
  }
  error_ = check(joints_, config_);
  if (!error_.empty() || !bus_->open(error_)) {
    return false;
  }
  if (!torque_off()) {
    bus_->close();
    return false;
  }
  read_errors_ = write_errors_ = 0;
  state_ = State::INACTIVE;
  return true;
}

bool ServoBridge::activate()
{
  if (state_ != State::INACTIVE) {
    error_ = "the bridge can only be activated from the inactive state";
    return false;
  }
  error_.clear();
  std::string error;
  if (!bus_->read(0.0, servo_, error) || servo_.size() != joints_.size()) {
    error_ = "no servo reading before torque-on: " + error;
    return false;
  }
  for (size_t i = 0; i < joints_.size(); ++i) {
    position_[i] = joints_[i].to_joint(servo_[i]);
  }
  error_ = implausible();
  if (!error_.empty()) {
    return false;
  }
  target_ = position_;
  // The target is set before the torque, so the servos hold where they are.
  if (!bus_->write(servo_, error) || !bus_->set_torque(true, error)) {
    error_ = "torque-on failed: " + error;
    torque_off();
    return false;
  }
  std::fill(velocity_.begin(), velocity_.end(), 0.0);
  std::fill(following_s_.begin(), following_s_.end(), 0.0);
  read_errors_ = write_errors_ = 0;
  unread_s_ = 0.0;
  limited_ = rate_limited_ = 0;
  state_ = State::ACTIVE;
  return true;
}

void ServoBridge::deactivate()
{
  if (state_ == State::CLOSED) {
    return;
  }
  error_.clear();
  state_ = torque_off() ? State::INACTIVE : State::FAULT;
}

void ServoBridge::close()
{
  if (state_ != State::CLOSED) {
    torque_off();
    bus_->close();
    state_ = State::CLOSED;
  }
}

bool ServoBridge::read(double period_s)
{
  if (state_ != State::ACTIVE && state_ != State::INACTIVE) {
    return false;
  }
  const double dt = std::isfinite(period_s) ? std::max(0.0, period_s) : 0.0;
  std::string error;
  if (!bus_->read(dt, servo_, error) || servo_.size() != joints_.size()) {
    unread_s_ += dt;
    return bus_error(read_errors_, "reading the servos", error);
  }
  read_errors_ = 0;
  const double span = dt + unread_s_;
  unread_s_ = 0.0;
  const double blend =
    config_.velocity_filter_s > 0.0 ? 1.0 - std::exp(-span / config_.velocity_filter_s) : 1.0;
  for (size_t i = 0; i < joints_.size(); ++i) {
    const double p = joints_[i].to_joint(servo_[i]);
    if (span > 0.0) {
      velocity_[i] += blend * ((p - position_[i]) / span - velocity_[i]);
    }
    position_[i] = p;
  }
  if (state_ != State::ACTIVE) {
    return true;  // torque is off: the legs may be moved by hand, for example to calibrate them
  }
  const std::string problem = implausible();
  if (!problem.empty()) {
    return fail(problem);
  }
  for (size_t i = 0; i < joints_.size(); ++i) {
    const double off = std::abs(position_[i] - target_[i]);
    following_s_[i] = off > config_.max_following_error_rad ? following_s_[i] + span : 0.0;
    if (following_s_[i] > config_.following_error_time_s) {
      return fail(
        joints_[i].name + " does not follow: " + std::to_string(off) + " rad from its target");
    }
  }
  return true;
}

bool ServoBridge::write(double period_s, const std::vector<double> & joint_commands)
{
  if (state_ == State::INACTIVE) {
    return true;  // torque is off: nothing is sent
  }
  if (state_ != State::ACTIVE) {
    return false;
  }
  if (joint_commands.size() != joints_.size()) {
    return fail("wrong number of joint commands");
  }
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (!std::isfinite(joint_commands[i])) {
      return fail(joints_[i].name + ": the command is not a finite number");
    }
  }
  const double dt =
    std::isfinite(period_s) ? std::clamp(period_s, 0.0, config_.max_period_s) : 0.0;
  std::vector<double> next(joints_.size()), servo(joints_.size());
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto & j = joints_[i];
    const double goal = std::clamp(joint_commands[i], j.lower_rad, j.upper_rad);
    limited_ += goal != joint_commands[i];
    const double step = j.max_velocity_rad_s * dt;
    const double delta = std::clamp(goal - target_[i], -step, step);
    rate_limited_ += std::abs(goal - target_[i]) > step + 1e-12;
    next[i] = target_[i] + delta;
    servo[i] = j.to_servo(next[i]);
  }
  std::string error;
  if (!bus_->write(servo, error)) {
    return bus_error(write_errors_, "writing the servo targets", error);
  }
  write_errors_ = 0;
  target_ = next;
  return true;
}

}  // namespace spiderx_firmware
