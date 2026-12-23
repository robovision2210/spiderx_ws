// The boundary between SpiderX and a servo controller.
//
// A real driver implements this class for one servo protocol. Everything above it (calibration,
// limits, fault handling, ros2_control) is common and is tested against VirtualServoBus.
// Positions are servo-shaft angles in rad, one per servo, in the order given at construction.
#ifndef SPIDERX_FIRMWARE__SERVO_BUS_HPP_
#define SPIDERX_FIRMWARE__SERVO_BUS_HPP_

#include <string>
#include <vector>

namespace spiderx_firmware
{

class ServoBus
{
public:
  virtual ~ServoBus() = default;

  // Every call returns false on failure and describes it in `error`. None may block for longer
  // than a control period.
  virtual bool open(std::string & error) = 0;
  virtual void close() noexcept = 0;
  virtual bool set_torque(bool on, std::string & error) = 0;
  // period_s: time since the previous read. Only the virtual bus uses it.
  virtual bool read(double period_s, std::vector<double> & servo_rad, std::string & error) = 0;
  virtual bool write(const std::vector<double> & servo_rad, std::string & error) = 0;
};

}  // namespace spiderx_firmware

#endif  // SPIDERX_FIRMWARE__SERVO_BUS_HPP_
