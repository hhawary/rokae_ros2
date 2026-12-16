// Read-only monitor for a real ROKAE arm that something else (HMI, another PC) is controlling.
//
// Connects with the xCore SDK and polls state queries only. It never sets the operate mode, motion
// control mode or power state, and never sends motion, so it will not interfere with the other
// controller. Do NOT use rokae_driver or the ros2_control plugin for this: they switch the arm to
// real-time mode and power it on.
//
// Publishes sensor_msgs/JointState on `joint_states_topic` (default /real_joint_states) and logs a one-line
// status summary once per second.
//
//   ros2 run rokae_hardware robot_status_monitor --ros-args -p robot_ip:=<controller IP>
#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <rokae/robot.h>

namespace {

const char *power_name(rokae::PowerState s) {
  switch (s) {
    case rokae::PowerState::on: return "on";
    case rokae::PowerState::off: return "off";
    case rokae::PowerState::estop: return "ESTOP";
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

const char *operation_name(rokae::OperationState s) {
  switch (s) {
    case rokae::OperationState::idle: return "idle";
    case rokae::OperationState::jog: return "jog";
    case rokae::OperationState::rtControlling: return "rt-controlling";
    case rokae::OperationState::drag: return "drag";
    case rokae::OperationState::rlProgram: return "rl-program";
    case rokae::OperationState::demo: return "demo";
    case rokae::OperationState::dynamicIdentify: return "dynamic-identify";
    case rokae::OperationState::frictionIdentify: return "friction-identify";
    default: return "other/unknown";
  }
}

template <typename Container>
std::string join(const Container &values) {
  std::string out = "[";
  char buf[32];
  for (size_t i = 0; i < values.size(); ++i) {
    snprintf(buf, sizeof(buf), "%s%.4f", i ? ", " : "", values[i]);
    out += buf;
  }
  return out + "]";
}

}  // namespace

class RobotStatusMonitor : public rclcpp::Node {
 public:
  RobotStatusMonitor() : Node("robot_status_monitor") {
    const auto robot_ip = declare_parameter<std::string>("robot_ip", "");
    const auto local_ip = declare_parameter<std::string>("local_ip", "");
    const int dof = declare_parameter<int>("dof", 6);
    const double rate_hz = declare_parameter<double>("rate_hz", 10.0);
    const auto topic = declare_parameter<std::string>("joint_states_topic", "/real_joint_states");

    if (robot_ip.empty()) {
      throw std::runtime_error("parameter robot_ip is required, e.g. -p robot_ip:=<controller IP>");
    }
    if (dof != 6 && dof != 7) {
      throw std::runtime_error("parameter dof must be 6 (xMateRobot) or 7 (xMateErProRobot)");
    }

    RCLCPP_INFO(get_logger(), "Connecting (read-only) to %s ...", robot_ip.c_str());
    try {
      if (dof == 7) {
        robot_ = std::make_shared<rokae::xMateErProRobot>(robot_ip, local_ip);
      } else {
        robot_ = std::make_shared<rokae::xMateRobot>(robot_ip, local_ip);
      }
    } catch (const std::exception &e) {
      throw std::runtime_error(std::string("could not connect to ") + robot_ip + ": " + e.what());
    }

    std::error_code ec;
    const auto info = robot_->robotInfo(ec);
    if (ec) {
      RCLCPP_WARN(get_logger(), "robotInfo failed: %s", ec.message().c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Connected: model=%s axes=%d controller=%s id=%s", info.type.c_str(),
                  info.joint_num, info.version.c_str(), info.id.c_str());
      if (info.joint_num != dof) {
        RCLCPP_WARN(get_logger(), "Robot has %d axes but dof:=%d was used; set dof to match.", info.joint_num, dof);
      }
    }
    RCLCPP_INFO(get_logger(), "SDK %s. Read-only: no mode, power or motion commands are sent.",
                rokae::BaseRobot::sdkVersion().c_str());

    for (int i = 1; i <= dof; ++i) joint_names_.push_back("joint" + std::to_string(i));
    pub_ = create_publisher<sensor_msgs::msg::JointState>(topic, 10);
    poll_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this]() { poll(); });
    log_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { log_summary(); });
  }

  ~RobotStatusMonitor() override {
    if (robot_) {
      std::error_code ec;
      robot_->disconnectFromRobot(ec);
    }
  }

 private:
  void poll() {
    std::error_code ec;
    auto pos = robot_->jointPos(ec);
    if (ec) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "jointPos failed: %s", ec.message().c_str());
      return;
    }
    ec.clear();
    auto vel = robot_->jointVel(ec);

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = joint_names_;
    msg.position.assign(pos.begin(), pos.begin() + std::min(pos.size(), joint_names_.size()));
    if (!ec) msg.velocity.assign(vel.begin(), vel.begin() + std::min(vel.size(), joint_names_.size()));
    pub_->publish(msg);
    last_pos_ = msg.position;
  }

  void log_summary() {
    std::error_code ec;
    const auto power = robot_->powerState(ec);
    ec.clear();
    const auto mode = robot_->operateMode(ec);
    ec.clear();
    const auto op = robot_->operationState(ec);
    ec.clear();
    const auto flange = robot_->posture(rokae::CoordinateType::flangeInBase, ec);
    const std::string flange_str = ec ? "n/a" : join(flange);
    RCLCPP_INFO(get_logger(), "power=%s mode=%s state=%s | joints(rad)=%s | flange[x y z rx ry rz](m,rad)=%s",
                power_name(power), mode_name(mode), operation_name(op), join(last_pos_).c_str(),
                flange_str.c_str());
  }

  std::shared_ptr<rokae::BaseRobot> robot_;
  std::vector<std::string> joint_names_;
  std::vector<double> last_pos_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr poll_timer_, log_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<RobotStatusMonitor>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("robot_status_monitor"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
