// VIRTUAL servos: a software model that opens no device. Development and tests only.
//
// Each servo moves towards its target as a first-order lag with a speed cap, and reports its
// position in steps of `resolution_rad`. There is NO load, friction, backlash or bus delay, so
// results on this bus say nothing about torque or about a particular real servo.
#ifndef SPIDERX_FIRMWARE__VIRTUAL_SERVO_BUS_HPP_
#define SPIDERX_FIRMWARE__VIRTUAL_SERVO_BUS_HPP_

#include <limits>
#include <string>
#include <vector>

#include "spiderx_firmware/servo_bus.hpp"

namespace spiderx_firmware
{

struct VirtualServoModel
{
  double time_constant_s = 0.05;   // assumed, not from a datasheet
  double max_speed_rad_s = 5.0;    // assumed, not from a datasheet
  double resolution_rad = 0.0015;  // about 4096 steps per turn
  // Fault injection for tests:
  double fail_after_s = std::numeric_limits<double>::infinity();  // every later read fails
  int stuck_servo = -1;                                           // index that never moves
};

class VirtualServoBus : public ServoBus
{
public:
  VirtualServoBus(std::vector<double> initial_servo_rad, VirtualServoModel model);

  bool open(std::string & error) override;
  void close() noexcept override;
  bool set_torque(bool on, std::string & error) override;
  bool read(double period_s, std::vector<double> & servo_rad, std::string & error) override;
  bool write(const std::vector<double> & servo_rad, std::string & error) override;

  bool torque_on() const {return torque_;}
  const std::vector<double> & targets() const {return target_;}
  VirtualServoModel & model() {return model_;}

private:
  std::vector<double> position_, target_;
  VirtualServoModel model_;
  double elapsed_s_ = 0.0;
  bool open_ = false, torque_ = false;
};

}  // namespace spiderx_firmware

#endif  // SPIDERX_FIRMWARE__VIRTUAL_SERVO_BUS_HPP_
