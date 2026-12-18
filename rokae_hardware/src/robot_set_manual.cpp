// Put the arm into manual mode with the drives powered off.
//
//   ros2 run rokae_hardware robot_set_manual <robot_ip> [local_ip] [--yes]
//
// Stop any other program that is controlling the arm first (e.g. rokae_moveit_launch.py):
// it holds the real-time connection and would fight this one.
// Nothing here moves the arm; it only stops motion control, selects manual mode and then cuts drive power.
#include <iostream>
#include <string>
#include <system_error>

#include "rokae/robot.h"

namespace {

const char *power_name(rokae::PowerState p) {
  switch (p) {
    case rokae::PowerState::on: return "on";
    case rokae::PowerState::off: return "off";
    case rokae::PowerState::estop: return "E-STOP";
    case rokae::PowerState::gstop: return "SAFETY-DOOR";
    default: return "unknown";
  }
}

const char *mode_name(rokae::OperateMode m) {
  switch (m) {
    case rokae::OperateMode::manual: return "manual";
    case rokae::OperateMode::automatic: return "auto";
    default: return "unknown";
  }
}

}  // namespace

int main(int argc, char **argv) {
  std::string robot_ip, local_ip;
  bool yes = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--yes") {
      yes = true;
    } else if (robot_ip.empty()) {
      robot_ip = arg;
    } else if (local_ip.empty()) {
      local_ip = arg;
    }
  }
  if (robot_ip.empty()) {
    std::cerr << "Usage: " << argv[0] << " <robot_ip> [local_ip] [--yes]\n";
    return 2;
  }

  try {
    rokae::xMateRobot robot(robot_ip, local_ip);
    std::error_code ec;

    auto report = [&](const char *label) {
      std::error_code e;
      const auto power = robot.powerState(e);
      const auto mode = robot.operateMode(e);
      std::cout << label << ": power=" << power_name(power) << " mode=" << mode_name(mode) << std::endl;
      return std::make_pair(power, mode);
    };

    const auto before = report("Before");
    if (before.first == rokae::PowerState::off && before.second == rokae::OperateMode::manual) {
      std::cout << "Already powered off and in manual mode. Nothing to do." << std::endl;
      return 0;
    }

    if (!yes) {
      std::cout << "This stops motion control, selects manual mode and then powers the drives off.\n"
                   "Type 'yes' to continue: " << std::flush;
      std::string answer;
      std::getline(std::cin, answer);
      if (answer != "yes") {
        std::cout << "Cancelled, nothing changed." << std::endl;
        return 1;
      }
    }

    robot.setMotionControlMode(rokae::MotionControlMode::Idle, ec);
    if (ec) std::cerr << "Warning: could not set idle: " << ec.message() << std::endl;

    // Manual mode first, then power off. If the controller refuses the mode change while powered, retry it after.
    ec.clear();
    robot.setOperateMode(rokae::OperateMode::manual, ec);
    const bool manual_first_failed = static_cast<bool>(ec);
    if (manual_first_failed) std::cerr << "Warning: manual mode failed: " << ec.message() << "; will retry after power off" << std::endl;

    ec.clear();
    robot.setPowerState(false, ec);
    if (ec) std::cerr << "Warning: power off failed: " << ec.message() << std::endl;

    if (manual_first_failed) {
      ec.clear();
      robot.setOperateMode(rokae::OperateMode::manual, ec);
      if (ec) std::cerr << "Warning: manual mode failed again: " << ec.message() << std::endl;
    }

    const auto after = report("After ");
    if (after.first == rokae::PowerState::off && after.second == rokae::OperateMode::manual) {
      std::cout << "Done." << std::endl;
      return 0;
    }
    std::cerr << "The arm is not in manual mode with power off. Use the teach pendant." << std::endl;
    return 1;
  } catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << std::endl;
    return 1;
  }
}
