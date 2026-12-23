// The safety core against virtual servos: no ROS, no device.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "spiderx_firmware/servo_bridge.hpp"
#include "spiderx_firmware/virtual_servo_bus.hpp"

using spiderx_firmware::BridgeConfig;
using spiderx_firmware::JointConfig;
using spiderx_firmware::ServoBridge;
using spiderx_firmware::ServoBus;
using spiderx_firmware::VirtualServoBus;
using spiderx_firmware::VirtualServoModel;
using State = ServoBridge::State;

namespace
{
constexpr double kDt = 0.01;

std::vector<JointConfig> two_joints()
{
  // One servo mounted the other way round, both with an offset.
  return {{"a", 1, 1, 0.3, -0.5, 0.6, 0.5}, {"b", 2, -1, -0.2, -0.4, 0.7, 0.5}};
}

// Forwards to a virtual bus and can refuse writes or torque-off.
class FaultyBus : public ServoBus
{
public:
  explicit FaultyBus(VirtualServoBus * bus)
  : bus_(bus) {}
  bool open(std::string & e) override {return bus_->open(e);}
  void close() noexcept override {bus_->close();}
  bool set_torque(bool on, std::string & e) override
  {
    if (!on && refuse_torque_off) {
      e = "no answer";
      return false;
    }
    return bus_->set_torque(on, e);
  }
  bool read(double dt, std::vector<double> & s, std::string & e) override
  {
    return bus_->read(dt, s, e);
  }
  bool write(const std::vector<double> & s, std::string & e) override
  {
    e = "no answer";
    return !refuse_writes && bus_->write(s, e);
  }
  bool refuse_writes = false, refuse_torque_off = false;

private:
  std::unique_ptr<VirtualServoBus> bus_;
};

struct Rig
{
  explicit Rig(std::vector<double> start = {0.0, 0.0}, BridgeConfig config = {})
  {
    const auto joints = two_joints();
    VirtualServoModel model;
    model.resolution_rad = 0.0;
    servos = new VirtualServoBus(
      {joints[0].to_servo(start[0]), joints[1].to_servo(start[1])}, model);
    bus = new FaultyBus(servos);
    bridge = std::make_unique<ServoBridge>(joints, config, std::unique_ptr<ServoBus>(bus));
  }
  bool start() {return bridge->open() && bridge->activate();}
  bool step(const std::vector<double> & command)
  {
    return bridge->read(kDt) && bridge->write(kDt, command);
  }
  VirtualServoBus * servos;
  FaultyBus * bus;
  std::unique_ptr<ServoBridge> bridge;
};
}  // namespace

TEST(Calibration, SignAndOffsetRoundTrip)
{
  for (const auto & j : two_joints()) {
    EXPECT_NEAR(j.to_joint(j.to_servo(0.25)), 0.25, 1e-12);
  }
  EXPECT_NEAR(two_joints()[1].to_servo(0.1), -0.3, 1e-12);
}

TEST(Configuration, EveryBadValueIsNamed)
{
  EXPECT_EQ(ServoBridge::check(two_joints(), {}), "");
  const auto problem = [](auto change) {
      auto joints = two_joints();
      change(joints[1]);
      return ServoBridge::check(joints, {});
    };
  EXPECT_NE(problem([](JointConfig & j) {j.servo_id = 1;}).find("servo_id"), std::string::npos);
  EXPECT_NE(
    problem([](JointConfig & j) {j.direction_sign = 0;}).find("direction_sign"),
    std::string::npos);
  EXPECT_NE(problem([](JointConfig & j) {j.name = "a";}).find("twice"), std::string::npos);
  EXPECT_NE(problem([](JointConfig & j) {j.lower_rad = 0.9;}).find("limits"), std::string::npos);
  EXPECT_NE(
    problem([](JointConfig & j) {j.zero_offset_rad = std::nan("");}).find("zero_offset"),
    std::string::npos);
  EXPECT_NE(
    problem([](JointConfig & j) {j.max_velocity_rad_s = 0.0;}).find("max_velocity"),
    std::string::npos);
  EXPECT_NE(ServoBridge::check({}, {}), "");
  BridgeConfig config;
  config.max_bus_errors = 0;
  EXPECT_NE(ServoBridge::check(two_joints(), config), "");
}

TEST(Activation, HoldsTheMeasuredPosture)
{
  Rig rig({0.2, -0.1});
  ASSERT_TRUE(rig.bridge->open());
  EXPECT_FALSE(rig.servos->torque_on());
  ASSERT_TRUE(rig.bridge->write(kDt, {0.5, 0.5}));  // inactive: nothing is sent
  ASSERT_TRUE(rig.bridge->activate());
  EXPECT_TRUE(rig.servos->torque_on());
  EXPECT_NEAR(rig.bridge->targets()[0], 0.2, 1e-12);
  EXPECT_NEAR(rig.bridge->targets()[1], -0.1, 1e-12);
}

TEST(Activation, RefusedOnAnImplausibleReading)
{
  Rig rig({0.0, 0.85});  // 0.15 past the soft limit: probably a wrong offset or sign
  EXPECT_FALSE(rig.start());
  EXPECT_FALSE(rig.servos->torque_on());
  EXPECT_NE(rig.bridge->error().find("b reads"), std::string::npos);
}

TEST(Limits, AJumpIsSlowedAndStopsAtTheSoftLimit)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  double previous = 0.0;
  for (int i = 0; i < 300; ++i) {
    ASSERT_TRUE(rig.step({5.0, -5.0})) << rig.bridge->error();
    const double t = rig.bridge->targets()[0];
    EXPECT_LE(t - previous, 0.5 * kDt + 1e-12);
    previous = t;
  }
  EXPECT_NEAR(rig.bridge->targets()[0], 0.6, 1e-12);
  EXPECT_NEAR(rig.bridge->targets()[1], -0.4, 1e-12);
  EXPECT_NEAR(rig.servos->targets()[1], two_joints()[1].to_servo(-0.4), 1e-12);
  EXPECT_GT(rig.bridge->limited(), 0u);
  EXPECT_GT(rig.bridge->rate_limited(), 0u);
}

TEST(Limits, AStalledLoopEarnsNoLargeStep)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  ASSERT_TRUE(rig.bridge->write(10.0, {0.5, 0.0}));
  EXPECT_LE(rig.bridge->targets()[0], 0.5 * BridgeConfig().max_period_s + 1e-12);
  const double before = rig.bridge->targets()[0];
  ASSERT_TRUE(rig.bridge->write(-1.0, {0.5, 0.0}));  // a clock step backwards
  EXPECT_DOUBLE_EQ(rig.bridge->targets()[0], before);
}

TEST(Limits, AStartJustOutsideTheSoftLimitReturnsSlowly)
{
  Rig rig({0.65, 0.0});
  ASSERT_TRUE(rig.start());
  ASSERT_TRUE(rig.step({0.65, 0.0}));
  EXPECT_NEAR(rig.bridge->targets()[0], 0.65 - 0.5 * kDt, 1e-12);
}

TEST(Faults, ANonFiniteCommandSwitchesTheTorqueOffAndLatches)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  EXPECT_FALSE(rig.step({std::nan(""), 0.0}));
  EXPECT_EQ(rig.bridge->state(), State::FAULT);
  EXPECT_FALSE(rig.servos->torque_on());
  EXPECT_FALSE(rig.step({0.0, 0.0}));       // still a fault
  EXPECT_FALSE(rig.bridge->activate());     // and not simply restarted
  rig.bridge->deactivate();                 // the operator's acknowledgement
  EXPECT_TRUE(rig.bridge->activate());
}

TEST(Faults, ReadErrorsAreToleratedBrieflyThenStop)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  rig.servos->model().fail_after_s = -1.0;
  EXPECT_TRUE(rig.step({0.0, 0.0}));
  EXPECT_TRUE(rig.step({0.0, 0.0}));
  EXPECT_FALSE(rig.step({0.0, 0.0}));
  EXPECT_EQ(rig.bridge->state(), State::FAULT);
  EXPECT_NE(rig.bridge->error().find("reading"), std::string::npos);
}

TEST(Faults, GoodReadsDoNotHideFailedWrites)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  rig.bus->refuse_writes = true;
  EXPECT_TRUE(rig.step({0.0, 0.0}));
  EXPECT_TRUE(rig.step({0.0, 0.0}));
  EXPECT_FALSE(rig.step({0.0, 0.0}));
  EXPECT_NE(rig.bridge->error().find("writing"), std::string::npos);
}

TEST(Faults, AStuckJointIsDetected)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  rig.servos->model().stuck_servo = 1;
  int steps = 0;
  while (rig.step({0.0, 0.6}) && steps < 1000) {
    ++steps;
  }
  EXPECT_EQ(rig.bridge->state(), State::FAULT);
  EXPECT_NE(rig.bridge->error().find("b does not follow"), std::string::npos);
  EXPECT_LT(steps, 60);  // 0.15 rad at 0.5 rad/s, then 0.25 s
}

TEST(Faults, AFailedTorqueOffIsReported)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  rig.bus->refuse_torque_off = true;
  EXPECT_FALSE(rig.step({std::nan(""), 0.0}));
  EXPECT_NE(rig.bridge->error().find("cut the servo power"), std::string::npos);
  rig.bridge->deactivate();
  EXPECT_EQ(rig.bridge->state(), State::FAULT);
}

TEST(State, VelocityFollowsARamp)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  for (int i = 1; i <= 100; ++i) {
    ASSERT_TRUE(rig.step({0.2 * i * kDt, 0.0}));
  }
  EXPECT_NEAR(rig.bridge->velocities()[0], 0.2, 0.01);
}

TEST(State, ClosingSwitchesTheTorqueOff)
{
  Rig rig;
  ASSERT_TRUE(rig.start());
  rig.bridge->close();
  EXPECT_FALSE(rig.servos->torque_on());
  EXPECT_FALSE(rig.bridge->read(kDt));
  EXPECT_FALSE(rig.bridge->write(kDt, {0.0, 0.0}));
  EXPECT_TRUE(rig.start());
}
