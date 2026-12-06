#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "unitree_legged_sdk/unitree_legged_sdk.h"

namespace go1_hardware {

class Go1SdkSystem final : public hardware_interface::SystemInterface {
  static constexpr std::size_t kJoints = 12;
  static constexpr std::array<const char *, kJoints> kMotorOrder{
      "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
      "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
      "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
      "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};

 public:
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareInfo &info) override {
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (info_.joints.size() != kJoints) {
      RCLCPP_ERROR(rclcpp::get_logger("Go1SdkSystem"), "Expected 12 Go1 joints.");
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (std::size_t i = 0; i < kJoints; ++i) {
      if (info_.joints[i].name != kMotorOrder[i]) {
        RCLCPP_ERROR(rclcpp::get_logger("Go1SdkSystem"),
                     "Joint %zu must be %s (Unitree motor order); got %s.", i,
                     kMotorOrder[i], info_.joints[i].name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (info_.joints[i].command_interfaces.size() != 1 ||
          info_.joints[i].command_interfaces[0].name != hardware_interface::HW_IF_EFFORT) {
        RCLCPP_ERROR(rclcpp::get_logger("Go1SdkSystem"), "Each joint needs one effort command interface.");
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (info_.joints[i].state_interfaces.size() < 2) {
        RCLCPP_ERROR(rclcpp::get_logger("Go1SdkSystem"), "Each joint needs position and velocity state interfaces.");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    const auto param = [this](const char *key, const std::string &fallback) {
      const auto it = info_.hardware_parameters.find(key);
      return it == info_.hardware_parameters.end() ? fallback : it->second;
    };
    robot_ip_ = param("robot_ip", "192.168.123.10");
    local_port_ = static_cast<uint16_t>(std::stoul(param("local_port", "8090")));
    target_port_ = static_cast<uint16_t>(std::stoul(param("target_port", "8007")));
    auto allow_actuation = param("allow_actuation", "false");
    std::transform(allow_actuation.begin(), allow_actuation.end(), allow_actuation.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    allow_actuation_ = allow_actuation == "true";
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    try {
      udp_ = std::make_unique<UNITREE_LEGGED_SDK::UDP>(
          UNITREE_LEGGED_SDK::LOWLEVEL, local_port_, robot_ip_.c_str(), target_port_);
      udp_->InitCmdData(command_);
      safety_ = std::make_unique<UNITREE_LEGGED_SDK::Safety>(UNITREE_LEGGED_SDK::LeggedType::Go1);
      imu_node_ = std::make_shared<rclcpp::Node>("go1_hardware_imu_publisher");
      imu_publisher_ = imu_node_->create_publisher<sensor_msgs::msg::Imu>(
          "/trunk_imu", rclcpp::SensorDataQoS());
    } catch (const std::exception &e) {
      RCLCPP_ERROR(rclcpp::get_logger("Go1SdkSystem"), "SDK setup failed: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    std::fill(position_.begin(), position_.end(), 0.0);
    std::fill(velocity_.begin(), velocity_.end(), 0.0);
    std::fill(effort_.begin(), effort_.end(), 0.0);
    std::fill(command_effort_.begin(), command_effort_.end(), 0.0);
    RCLCPP_WARN(rclcpp::get_logger("Go1SdkSystem"),
                "Low-level Go1 interface active; allow_actuation=%s. Ensure robot is secured before enabling torque commands.",
                allow_actuation_ ? "true" : "false");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    command_effort_.fill(0.0);
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (std::size_t i = 0; i < kJoints; ++i) {
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_[i]);
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_[i]);
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &effort_[i]);
    }
    return interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (std::size_t i = 0; i < kJoints; ++i) {
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &command_effort_[i]);
    }
    return interfaces;
  }

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override {
    if (!allow_actuation_) return hardware_interface::return_type::OK;
    // This SDK socket is non-blocking. No response is normal before the first
    // command or while the robot is not in low-level mode; don't deactivate the
    // ros2_control component just because a packet hasn't arrived yet.
    if (udp_->Recv() <= 0) {
      RCLCPP_WARN_ONCE(rclcpp::get_logger("Go1SdkSystem"),
                       "No low-level state packet received yet; withholding effort until feedback arrives.");
      return hardware_interface::return_type::OK;
    }
    udp_->GetRecv(state_);
    state_received_ = true;
    last_state_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO_ONCE(rclcpp::get_logger("Go1SdkSystem"),
                     "Received low-level state from the Go1; joint and IMU feedback are live.");
    for (std::size_t i = 0; i < kJoints; ++i) {
      position_[i] = state_.motorState[i].q;
      velocity_[i] = state_.motorState[i].dq;
      effort_[i] = state_.motorState[i].tauEst;
    }
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = imu_node_->now();
    imu.header.frame_id = "imu_link";
    imu.orientation.w = state_.imu.quaternion[0];
    imu.orientation.x = state_.imu.quaternion[1];
    imu.orientation.y = state_.imu.quaternion[2];
    imu.orientation.z = state_.imu.quaternion[3];
    imu.angular_velocity.x = state_.imu.gyroscope[0];
    imu.angular_velocity.y = state_.imu.gyroscope[1];
    imu.angular_velocity.z = state_.imu.gyroscope[2];
    imu.linear_acceleration.x = state_.imu.accelerometer[0];
    imu.linear_acceleration.y = state_.imu.accelerometer[1];
    imu.linear_acceleration.z = state_.imu.accelerometer[2];
    imu_publisher_->publish(imu);
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override {
    if (!allow_actuation_) return hardware_interface::return_type::OK;
    const bool feedback_fresh = state_received_ &&
        std::chrono::steady_clock::now() - last_state_time_ < std::chrono::milliseconds(100);
    for (std::size_t i = 0; i < kJoints; ++i) {
      auto &motor = command_.motorCmd[i];
      motor.mode = 0x0A;
      motor.q = UNITREE_LEGGED_SDK::PosStopF;
      motor.dq = UNITREE_LEGGED_SDK::VelStopF;
      motor.Kp = 0.0f;
      motor.Kd = 0.0f;
      motor.tau = feedback_fresh
          ? static_cast<float>(std::clamp(command_effort_[i], -effort_limit(i), effort_limit(i)))
          : 0.0f;
    }
    if (feedback_fresh) {
      safety_->PositionLimit(command_);
      const int protect = safety_->PowerProtect(command_, state_, 1);
      if (protect < 0) return hardware_interface::return_type::ERROR;
    }
    udp_->SetSend(command_);
    return udp_->Send() < 0 ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
  }

 private:
  static double effort_limit(std::size_t i) {
    constexpr std::array<double, 3> limits{23.7, 23.7, 35.55};
    return limits[i % 3];
  }
  std::string robot_ip_;
  uint16_t local_port_{8090}, target_port_{8007};
  bool allow_actuation_{false};
  bool state_received_{false};
  std::chrono::steady_clock::time_point last_state_time_{};
  std::array<double, kJoints> position_{}, velocity_{}, effort_{}, command_effort_{};
  UNITREE_LEGGED_SDK::LowCmd command_{};
  UNITREE_LEGGED_SDK::LowState state_{};
  std::unique_ptr<UNITREE_LEGGED_SDK::UDP> udp_;
  std::unique_ptr<UNITREE_LEGGED_SDK::Safety> safety_;
  rclcpp::Node::SharedPtr imu_node_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
};

}  // namespace go1_hardware

PLUGINLIB_EXPORT_CLASS(go1_hardware::Go1SdkSystem, hardware_interface::SystemInterface)
