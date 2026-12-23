// Offline: plays a file of joint commands through ServoBridge into VIRTUAL servos and prints what
// happened as one JSON object. No ROS, no device, no simulator.
//
//   servo_replay JOINTS.csv COMMANDS.csv PERIOD_S TIME_CONSTANT_S MAX_SPEED_RAD_S RESOLUTION_RAD
//
// JOINTS.csv: name,servo_id,direction_sign,zero_offset_rad,soft_lower,soft_upper,max_velocity
// COMMANDS.csv: one row per control period, one joint position (rad) per column, same order.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "spiderx_firmware/servo_bridge.hpp"
#include "spiderx_firmware/virtual_servo_bus.hpp"

namespace
{
using spiderx_firmware::BridgeConfig;
using spiderx_firmware::JointConfig;
using spiderx_firmware::ServoBridge;

std::vector<std::vector<std::string>> rows(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot read " + path);
  }
  std::vector<std::vector<std::string>> out;
  std::string line, cell;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    out.emplace_back();
    std::istringstream cells(line);
    while (std::getline(cells, cell, ',')) {
      out.back().push_back(cell);
    }
  }
  return out;
}

int run(char ** argv)
{
  std::vector<JointConfig> joints;
  for (const auto & r : rows(argv[1])) {
    if (r.size() != 7) {
      throw std::runtime_error("a joint row needs 7 values");
    }
    joints.push_back(
      {r[0], std::stoi(r[1]), std::stoi(r[2]), std::stod(r[3]), std::stod(r[4]), std::stod(r[5]),
        std::stod(r[6])});
  }
  std::vector<std::vector<double>> commands;
  for (const auto & r : rows(argv[2])) {
    if (r.size() != joints.size()) {
      throw std::runtime_error("a command row does not match the joints");
    }
    commands.emplace_back();
    for (const auto & v : r) {
      commands.back().push_back(std::stod(v));
    }
  }
  if (commands.empty()) {
    throw std::runtime_error("no commands");
  }
  const double period = std::stod(argv[3]);
  spiderx_firmware::VirtualServoModel model;
  model.time_constant_s = std::stod(argv[4]);
  model.max_speed_rad_s = std::stod(argv[5]);
  model.resolution_rad = std::stod(argv[6]);

  std::vector<double> initial;
  for (size_t i = 0; i < joints.size(); ++i) {
    initial.push_back(joints[i].to_servo(commands[0][i]));
  }
  ServoBridge bridge(
    joints, BridgeConfig(), std::make_unique<spiderx_firmware::VirtualServoBus>(initial, model));
  bool ok = bridge.open() && bridge.activate();
  double worst = 0.0;
  size_t worst_joint = 0, steps = 0;
  for (; ok && steps < commands.size(); ++steps) {
    ok = bridge.read(period);
    // The command sent one period earlier is what this reading should match.
    const auto & wanted = commands[steps == 0 ? 0 : steps - 1];
    for (size_t i = 0; ok && i < joints.size(); ++i) {
      const double off = std::abs(bridge.positions()[i] - wanted[i]);
      if (off > worst) {
        worst = off;
        worst_joint = i;
      }
    }
    ok = ok && bridge.write(period, commands[steps]);
  }
  std::printf(
    "{\"completed\": %s, \"steps\": %zu, \"max_tracking_error_rad\": %.6f, "
    "\"worst_joint\": \"%s\", \"cut_at_limit\": %lu, \"slowed\": %lu, \"error\": \"%s\"}\n",
    ok ? "true" : "false", steps, worst, joints[worst_joint].name.c_str(),
    static_cast<unsigned long>(bridge.limited()),       // NOLINT(runtime/int)
    static_cast<unsigned long>(bridge.rate_limited()),  // NOLINT(runtime/int)
    bridge.error().c_str());
  return ok ? 0 : 1;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 7) {
    std::cerr << "usage: servo_replay JOINTS.csv COMMANDS.csv PERIOD_S TIME_CONSTANT_S "
      "MAX_SPEED_RAD_S RESOLUTION_RAD\n";
    return 2;
  }
  try {
    return run(argv);
  } catch (const std::exception & e) {
    std::cerr << "servo_replay: " << e.what() << "\n";
    return 2;
  }
}
