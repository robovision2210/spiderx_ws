// The safety core between joint commands and a servo bus. It has no ROS dependency.
//
//   servo = zero_offset + direction_sign * joint   (config/actuator_interface_template.yaml)
//
// What it guarantees while active, whatever the controllers ask for:
//   - the first target after activation is the measured posture (no jump);
//   - a target never leaves the joint's soft limits, except on the way back in from there;
//   - a target never changes faster than max_velocity_rad_s;
//   - a fault switches the torque off and stays latched until deactivate().
// Faults: a non-finite command, repeated bus errors, an implausible reading, or a joint that does
// not follow its target. TORQUE OFF LETS A STANDING ROBOT DROP. That is the right reaction only
// while the robot is lifted on a stand; a physical emergency stop is still required.
#ifndef SPIDERX_FIRMWARE__SERVO_BRIDGE_HPP_
#define SPIDERX_FIRMWARE__SERVO_BRIDGE_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "spiderx_firmware/servo_bus.hpp"

namespace spiderx_firmware
{

struct JointConfig
{
  std::string name;
  int servo_id = -1;
  int direction_sign = 0;        // +1 or -1, measured on the robot
  double zero_offset_rad = 0.0;  // servo reading at the URDF zero
  double lower_rad = 0.0;        // soft limits
  double upper_rad = 0.0;
  double max_velocity_rad_s = 0.0;

  double to_servo(double joint) const {return zero_offset_rad + direction_sign * joint;}
  double to_joint(double servo) const {return direction_sign * (servo - zero_offset_rad);}
};

struct BridgeConfig
{
  double plausible_margin_rad = 0.10;     // a reading this far past a soft limit is a fault
  double max_following_error_rad = 0.15;  // measured vs the target sent before it ...
  double following_error_time_s = 0.25;   // ... for this long is a fault
  int max_bus_errors = 3;                 // consecutive failed reads or writes
  double max_period_s = 0.05;             // a stalled loop earns no larger step than this
  double velocity_filter_s = 0.05;        // low-pass of the velocity derived from positions
};

class ServoBridge
{
public:
  enum class State {CLOSED, INACTIVE, ACTIVE, FAULT};

  ServoBridge(
    std::vector<JointConfig> joints, BridgeConfig config, std::unique_ptr<ServoBus> bus);
  ~ServoBridge();

  // The first problem in the configuration, or an empty string.
  static std::string check(const std::vector<JointConfig> & joints, const BridgeConfig & config);

  bool open();        // CLOSED -> INACTIVE, torque off
  bool activate();    // INACTIVE -> ACTIVE, torque on, holding the measured posture
  void deactivate();  // torque off; also clears a fault
  void close();

  bool read(double period_s);
  bool write(double period_s, const std::vector<double> & joint_commands);

  State state() const {return state_;}
  const std::string & error() const {return error_;}
  const std::vector<double> & positions() const {return position_;}
  const std::vector<double> & velocities() const {return velocity_;}
  const std::vector<double> & targets() const {return target_;}  // joint targets last sent
  uint64_t limited() const {return limited_;}            // commands cut at a soft limit
  uint64_t rate_limited() const {return rate_limited_;}  // targets slowed down

private:
  bool fail(const std::string & reason);
  bool bus_error(int & count, const std::string & what, const std::string & error);
  bool torque_off();
  std::string implausible() const;

  std::vector<JointConfig> joints_;
  BridgeConfig config_;
  std::unique_ptr<ServoBus> bus_;
  State state_ = State::CLOSED;
  std::string error_;
  std::vector<double> position_, velocity_, target_, servo_, following_s_;
  uint64_t limited_ = 0, rate_limited_ = 0;
  int read_errors_ = 0, write_errors_ = 0;  // counted apart: a good read must not hide bad writes
  double unread_s_ = 0.0;  // time covered by failed reads, for the velocity estimate
};

}  // namespace spiderx_firmware

#endif  // SPIDERX_FIRMWARE__SERVO_BRIDGE_HPP_
