#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cerrno>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <stdexcept>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "unitree_legged_sdk/unitree_legged_sdk.h"

namespace go1_hardware
{

class Go1SdkSystem final
    : public hardware_interface::SystemInterface
{
public:

    ~Go1SdkSystem() override { stop_receiver(); }

    static constexpr std::size_t kJoints = 12;

    static constexpr std::array<const char *, kJoints>
        kMotorOrder{
            "FR_hip_joint",
            "FR_thigh_joint",
            "FR_calf_joint",

            "FL_hip_joint",
            "FL_thigh_joint",
            "FL_calf_joint",

            "RR_hip_joint",
            "RR_thigh_joint",
            "RR_calf_joint",

            "RL_hip_joint",
            "RL_thigh_joint",
            "RL_calf_joint"
        };

    // ==========================================
    // INITIALIZATION
    // ==========================================

    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo &info) override
    {
        if (
            hardware_interface::SystemInterface::on_init(info)
            != hardware_interface::CallbackReturn::SUCCESS
        )
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (info_.joints.size() != kJoints)
        {
            RCLCPP_ERROR(
                logger_,
                "Expected 12 joints, received %zu.",
                info_.joints.size()
            );

            return hardware_interface::CallbackReturn::ERROR;
        }

        for (std::size_t i = 0; i < kJoints; ++i)
        {
            const auto &joint = info_.joints[i];

            if (joint.name != kMotorOrder[i])
            {
                RCLCPP_ERROR(
                    logger_,
                    "Incorrect motor order at index %zu: "
                    "expected %s, received %s.",
                    i,
                    kMotorOrder[i],
                    joint.name.c_str()
                );

                return hardware_interface::CallbackReturn::ERROR;
            }

            for (const auto *required : {"effort","position","velocity","kp","kd"}) {
                if (std::none_of(joint.command_interfaces.begin(),joint.command_interfaces.end(),
                    [required](const auto &v){return v.name==required;}))
                    return hardware_interface::CallbackReturn::ERROR;
            }

            for (const auto *required : {
                hardware_interface::HW_IF_POSITION,
                hardware_interface::HW_IF_VELOCITY,
                hardware_interface::HW_IF_EFFORT})
            {
                const auto found = std::any_of(
                    joint.state_interfaces.begin(),
                    joint.state_interfaces.end(),
                    [required](const auto &interface)
                    {
                        return interface.name == required;
                    }
                );

                if (!found)
                {
                    RCLCPP_ERROR(
                        logger_,
                        "Joint %s is missing state interface %s.",
                        joint.name.c_str(),
                        required
                    );

                    return hardware_interface::CallbackReturn::ERROR;
                }
            }
        }

        const auto param =
            [this](
                const std::string &name,
                const std::string &default_value)
            {
                const auto it =
                    info_.hardware_parameters.find(name);

                return it != info_.hardware_parameters.end()
                    ? it->second
                    : default_value;
            };

        try
        {
            const auto limit_text = param("test_torque_limit", "0.5");
            std::size_t parsed = 0;
            test_torque_limit_ = std::stod(limit_text, &parsed);
            if (parsed != limit_text.size() || !std::isfinite(test_torque_limit_) ||
                test_torque_limit_ <= 0.0 || test_torque_limit_ > 35.55)
                throw std::invalid_argument("test_torque_limit must be finite, positive and at most 35.55 Nm");
            RCLCPP_WARN(logger_, "Per-joint test torque cap: %.3f Nm", test_torque_limit_);
            robot_ip_ = param(
                "robot_ip",
                "192.168.123.10"
            );

            const auto local =
                std::stoul(param("local_port", "8090"));

            const auto target =
                std::stoul(param("target_port", "8007"));

            if (
                local == 0 || local > 65535 ||
                target == 0 || target > 65535
            )
            {
                throw std::out_of_range("Invalid UDP port");
            }

            local_port_ = static_cast<uint16_t>(local);
            target_port_ = static_cast<uint16_t>(target);

            std::string allow =
                param("allow_actuation", "false");

            std::transform(
                allow.begin(),
                allow.end(),
                allow.begin(),
                [](unsigned char c)
                {
                    return std::tolower(c);
                }
            );

            if (allow != "true" && allow != "false")
                throw std::invalid_argument("Invalid allow_actuation");
            allow_actuation_ = (allow == "true");

            std::string initialization =
                param("allow_udp_initialization", "false");

            std::transform(
                initialization.begin(),
                initialization.end(),
                initialization.begin(),
                [](unsigned char c)
                {
                    return std::tolower(c);
                }
            );

            if (initialization != "true" && initialization != "false")
                throw std::invalid_argument("Invalid allow_udp_initialization");
            allow_udp_initialization_ = (initialization == "true");

            if (allow_actuation_ && allow_udp_initialization_)
            {
                RCLCPP_ERROR(logger_,
                    "Actuation and diagnostic initialization cannot be enabled together.");
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(
                logger_,
                "Invalid hardware parameters: %s",
                e.what()
            );

            return hardware_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(
            logger_,
            "Robot IP: %s",
            robot_ip_.c_str()
        );

        RCLCPP_INFO(
            logger_,
            "Local UDP port: %u",
            static_cast<unsigned>(local_port_)
        );

        RCLCPP_INFO(
            logger_,
            "Target UDP port: %u",
            static_cast<unsigned>(target_port_)
        );

        RCLCPP_WARN(
            logger_,
            "Motor transmission permission: %s", allow_actuation_ ? "enabled" : "disabled"
        );

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    // ==========================================
    // CONFIGURATION
    // ==========================================

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State &) override
    {
        try
        {
            udp_ = std::make_unique<
                UNITREE_LEGGED_SDK::UDP>(
                    UNITREE_LEGGED_SDK::LOWLEVEL,
                    local_port_,
                    robot_ip_.c_str(),
                    target_port_
                );

            udp_->InitCmdData(command_);

            imu_node_ = std::make_shared<rclcpp::Node>(
                "go1_hardware_imu_publisher"
            );

            imu_publisher_ =
                imu_node_->create_publisher<
                    sensor_msgs::msg::Imu>(
                        "/trunk_imu",
                        rclcpp::SensorDataQoS()
                    );

            RCLCPP_INFO(
                logger_,
                "SDK initialized: local port=%u, target=%s:%u",
                static_cast<unsigned>(local_port_),
                robot_ip_.c_str(),
                static_cast<unsigned>(target_port_)
            );
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(
                logger_,
                "SDK initialization failed: %s",
                e.what()
            );

            return hardware_interface::CallbackReturn::ERROR;
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    // ==========================================
    // ACTIVATION
    // ==========================================

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &) override
    {
        if (!udp_)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

        invalidate_feedback();

        command_effort_.fill(std::numeric_limits<double>::quiet_NaN());
        for(auto &v : native_cmd_) v.fill(std::numeric_limits<double>::quiet_NaN());
        gain_time_=0.0;

        previous_tau_.fill(0.0);
        active_ = true;
        reconnect_attempts_ = 0;
        last_reconnect_attempt_ = std::chrono::steady_clock::now();
        start_receiver();
        if (allow_actuation_ && !send_zero_torque())
        {
            active_ = false;
            stop_receiver();
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (allow_actuation_)
            RCLCPP_INFO(logger_, "Zero-torque startup packet transmitted.");
        // Probe is one-shot per plugin instance, including across reactivation.

        RCLCPP_INFO(
            logger_,
            "Go1 hardware interface activated."
        );

        if (allow_actuation_)
            RCLCPP_WARN(logger_, "Motor transmission requires fresh feedback and finite controller efforts.");
        else if (allow_udp_initialization_)
            RCLCPP_WARN(logger_, "ACTIVE diagnostic: default LowCmd packets can move the robot. Bounded probe only; no controller effort.");
        else
            RCLCPP_INFO(logger_, "Passive diagnostic mode. All outbound motor packets are disabled.");

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    // ==========================================
    // DEACTIVATION
    // ==========================================

    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &) override
    {
        if (active_ && allow_actuation_ && !send_zero_torque())
            RCLCPP_ERROR(logger_, "Shutdown zero-torque transmission failed.");
        active_ = false;
        stop_receiver();
        if (probe_started_) probe_finished_ = true;

        command_effort_.fill(std::numeric_limits<double>::quiet_NaN());
        for(auto &v : native_cmd_) v.fill(std::numeric_limits<double>::quiet_NaN());
        gain_time_=0.0;

        invalidate_feedback();

        RCLCPP_INFO(
            logger_,
            "Go1 hardware interface deactivated. "
            "UDP transmission stopped."
        );

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    // ==========================================
    // STATE INTERFACES
    // ==========================================

    std::vector<hardware_interface::StateInterface>
    export_state_interfaces() override
    {
        std::vector<hardware_interface::StateInterface>
            interfaces;

        interfaces.reserve(kJoints * 3);

        for (std::size_t i = 0; i < kJoints; ++i)
        {
            interfaces.emplace_back(
                info_.joints[i].name,
                hardware_interface::HW_IF_POSITION,
                &position_[i]
            );

            interfaces.emplace_back(
                info_.joints[i].name,
                hardware_interface::HW_IF_VELOCITY,
                &velocity_[i]
            );

            interfaces.emplace_back(
                info_.joints[i].name,
                hardware_interface::HW_IF_EFFORT,
                &effort_[i]
            );
        }

        return interfaces;
    }

    // ==========================================
    // COMMAND INTERFACES
    // ==========================================

    std::vector<hardware_interface::CommandInterface>
    export_command_interfaces() override
    {
        std::vector<hardware_interface::CommandInterface>
            interfaces;

        interfaces.reserve(kJoints);

        for (std::size_t i = 0; i < kJoints; ++i)
        {
            interfaces.emplace_back(
                info_.joints[i].name,
                hardware_interface::HW_IF_EFFORT,
                &command_effort_[i]
            );
            const std::array<const char*,4> names{"position","velocity","kp","kd"};
            for(size_t k=0;k<4;++k) interfaces.emplace_back(info_.joints[i].name,names[k],&native_cmd_[k][i]);
        }

        return interfaces;
    }

    // ==========================================
    // READ ROBOT FEEDBACK
    // ==========================================

    hardware_interface::return_type read(
        const rclcpp::Time &time,
        const rclcpp::Duration &) override
    {
        if (!active_)
        {
            return hardware_interface::return_type::OK;
        }

        if (!udp_ || !imu_node_ || !imu_publisher_)
        {
            return hardware_interface::return_type::ERROR;
        }

        // Keep SDK socket polling out of ros2_control's update callback. The Go1
        // SDK examples run UDP receive independently from control/send loops.
        const auto generation = rx_generation_.load(std::memory_order_acquire);
        const bool fresh_feedback = generation > consumed_rx_generation_ &&
            rx_accessible_.load(std::memory_order_acquire);
        const int received = rx_last_result_.load(std::memory_order_relaxed);
        RCLCPP_INFO_THROTTLE(
            logger_, *imu_node_->get_clock(), 2000,
            "UDP diagnostics | Recv return: %d | Total: %llu | "
            "Sent: %llu | Received: %llu | Send errors: %llu | "
            "Flag errors: %llu | CRC errors: %llu | Lost packets: %llu | "
            "Accessible: %s | Recv errno: %d",
            received,
            static_cast<unsigned long long>(rx_total_count_.load()),
            static_cast<unsigned long long>(udp_->udpState.SendCount),
            static_cast<unsigned long long>(rx_recv_count_.load()),
            static_cast<unsigned long long>(udp_->udpState.SendError),
            static_cast<unsigned long long>(rx_flag_errors_.load()),
            static_cast<unsigned long long>(rx_crc_errors_.load()),
            static_cast<unsigned long long>(rx_lost_packets_.load()),
            rx_accessible_.load() ? "true" : "false",
            rx_last_errno_.load(std::memory_order_relaxed)
        );

        if (!fresh_feedback)
        {
            if (
                state_received_ &&
                std::chrono::steady_clock::now()
                    - last_state_time_
                    > std::chrono::milliseconds(100)
            )
            {
                invalidate_feedback();

                RCLCPP_WARN(
                    logger_,
                    "Go1 feedback became stale."
                );
            }

            // A stale SDK socket may stop delivering after a transient socket or
            // endpoint error. Recreate it a few times, but never clear the motor
            // transmission fault latch or resume controller commands automatically.
            const auto now = std::chrono::steady_clock::now();
            if (ever_state_received_ && !state_received_ && reconnect_attempts_ < 3 &&
                now - last_reconnect_attempt_ >= std::chrono::seconds(2))
            {
                last_reconnect_attempt_ = now;
                ++reconnect_attempts_;
                stop_receiver();
                try
                {
                    udp_.reset();
                    udp_ = std::make_unique<UNITREE_LEGGED_SDK::UDP>(
                        UNITREE_LEGGED_SDK::LOWLEVEL,
                        local_port_, robot_ip_.c_str(), target_port_);
                    udp_->InitCmdData(command_);
                    rx_accessible_.store(false, std::memory_order_release);
                    rx_last_result_.store(-2, std::memory_order_relaxed);
                    rx_generation_.store(0, std::memory_order_release);
                    rx_total_count_.store(0, std::memory_order_relaxed);
                    rx_recv_count_.store(0, std::memory_order_relaxed);
                    rx_flag_errors_.store(0, std::memory_order_relaxed);
                    rx_crc_errors_.store(0, std::memory_order_relaxed);
                    rx_lost_packets_.store(0, std::memory_order_relaxed);
                    consumed_rx_generation_ = 0;
                    start_receiver();
                    RCLCPP_WARN(logger_,
                        "Reopened Go1 UDP feedback socket (attempt %u/3); motor fault latch remains set.",
                        reconnect_attempts_);
                }
                catch (const std::exception &e)
                {
                    RCLCPP_ERROR(logger_, "Go1 UDP socket reopen failed: %s", e.what());
                }
            }

            RCLCPP_WARN_THROTTLE(
                logger_,
                *imu_node_->get_clock(),
                5000,
                "Waiting for low-level Go1 feedback."
            );

            return hardware_interface::return_type::OK;
        }

        UNITREE_LEGGED_SDK::LowState received_state{};

        udp_->GetRecv(received_state);
        consumed_rx_generation_ = generation;

        // Check joint feedback for invalid floating-point values.

        for (std::size_t i = 0; i < kJoints; ++i)
        {
            const auto &motor =
                received_state.motorState[i];

            if (
                !std::isfinite(motor.q) ||
                !std::isfinite(motor.dq) ||
                !std::isfinite(motor.tauEst)
            )
            {
                invalidate_feedback();

                RCLCPP_WARN_THROTTLE(
                    logger_,
                    *imu_node_->get_clock(),
                    5000,
                    "Invalid motor feedback received."
                );

                return hardware_interface::return_type::OK;
            }
        }

        const bool first_feedback = !state_received_;

        state_ = received_state;

        state_received_ = true;
        ever_state_received_ = true;

        last_state_time_ =
            std::chrono::steady_clock::now();

        if (first_feedback)
        {
            RCLCPP_INFO(
                logger_,
                "Low-level Go1 feedback received."
            );
        }

        for (std::size_t i = 0; i < kJoints; ++i)
        {
            position_[i] = state_.motorState[i].q;

            velocity_[i] = state_.motorState[i].dq;

            effort_[i] = state_.motorState[i].tauEst;
        }
        RCLCPP_INFO_THROTTLE(
            logger_,
            *imu_node_->get_clock(),
            2000,
            "ROS state updated | q[0]=%.4f | "
            "dq[0]=%.4f | effort[0]=%.4f",
            position_[0],
            velocity_[0],
            effort_[0]
        );

        publish_imu(time);

        return hardware_interface::return_type::OK;
    }

    // ==========================================
    // WRITE: UDP COMMUNICATION DIAGNOSTIC
    // ==========================================

    hardware_interface::return_type write(
        const rclcpp::Time &,
        const rclcpp::Duration &period) override
    {
        using Return = hardware_interface::return_type;
        if (active_ && imu_node_)
        {
            const bool valid = std::all_of(
                command_effort_.begin(),
                command_effort_.end(),
                [](double value)
                {
                    return std::isfinite(value);
                });

            RCLCPP_INFO_THROTTLE(
                logger_, *imu_node_->get_clock(), 2000,
                "Controller input | Feedback: %s | Efforts: %s | "
                "FR=[%.3f, %.3f, %.3f] | "
                "FL=[%.3f, %.3f, %.3f] | "
                "RR=[%.3f, %.3f, %.3f] | "
                "RL=[%.3f, %.3f, %.3f]",
                state_received_ ? "VALID" : "INVALID",
                valid ? "FINITE" : "INVALID",
                command_effort_[0],
                command_effort_[1],
                command_effort_[2],
                command_effort_[3],
                command_effort_[4],
                command_effort_[5],
                command_effort_[6],
                command_effort_[7],
                command_effort_[8],
                command_effort_[9],
                command_effort_[10],
                command_effort_[11]);
        }
        if (active_ && allow_actuation_)
        {
            const bool fresh = state_received_ &&
                std::chrono::steady_clock::now() - last_state_time_ <
                    std::chrono::milliseconds(100);
            bool finite = std::all_of(
                command_effort_.begin(), command_effort_.end(),
                [](double value) { return std::isfinite(value); });
            for(const auto &v:native_cmd_) for(double x:v) finite=finite && std::isfinite(x);
            if (transmission_fault_)
            {
                RCLCPP_ERROR_THROTTLE(logger_, *imu_node_->get_clock(), 2000,
                    "Fault latched: requesting zero torque, controller output ignored. "
                    "Stop the launch to release.");
                return send_zero_torque() ? Return::OK : Return::ERROR;
            }
            if (!fresh || !finite)
            {
                if (transmission_started_)
                {
                    transmission_fault_ = true;
                    RCLCPP_ERROR(logger_,
                        "Transmission fault latched: feedback_fresh=%s commands_finite=%s "
                        "feedback_age_ms=%.3f sent=%llu received=%llu",
                        fresh ? "true" : "false", finite ? "true" : "false",
                        std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - last_state_time_).count(),
                        static_cast<unsigned long long>(udp_->udpState.SendCount),
                        static_cast<unsigned long long>(udp_->udpState.RecvCount));
                    log_motor_snapshot("Last feedback and transmitted targets at fault");
                    return send_zero_torque() ? Return::OK : Return::ERROR;
                }
                return Return::OK;
            }
            if (!udp_) return Return::ERROR;
            // Native motor PD commissioning. The cap bounds the estimated PD demand,
            // not the firmware's actual instantaneous torque.
            constexpr std::array<double,3> lo{-0.863,-0.686,-2.818}, hi{0.863,4.501,-0.888};
            bool moving=false;
            for(size_t i=0;i<kJoints;++i) {
                const double q=position_[i], dq=velocity_[i];
                const double kp=native_cmd_[2][i], kd=native_cmd_[3][i];
                moving=moving || kp>0.0;
                if(!std::isfinite(q)||!std::isfinite(dq)||std::abs(dq)>2.0||
                   q<lo[i%3]-0.03||q>hi[i%3]+0.03||kp<0||kd<0||
                   (kp>0 && (native_cmd_[0][i]<lo[i%3]||native_cmd_[0][i]>hi[i%3]))) {
                    transmission_fault_=true;
                    RCLCPP_ERROR(logger_,"NATIVE PD ABORT: joint %zu outside commissioning bounds",i);
                    return send_zero_torque()?Return::OK:Return::ERROR;
                }
            }
            gain_time_=moving?std::min(2.0,gain_time_+std::clamp(period.seconds(),0.0,0.002)):0.0;
            for(size_t i=0;i<kJoints;++i) {
                auto &m=command_.motorCmd[i];
                const double q=position_[i], dq=velocity_[i];
                const double kp=std::clamp(native_cmd_[2][i],0.0,45.0)*gain_time_/2.0;
                const double kd=std::clamp(native_cmd_[3][i],0.0,3.0);
                const double target=std::clamp(native_cmd_[0][i],lo[i%3],hi[i%3]);
                const double error=std::clamp(target-q,-0.20,0.20);
                const double demand=kp*std::abs(error)+kd*std::abs(dq);
                const double scale=demand>test_torque_limit_?test_torque_limit_/demand:1.0;
                m.mode=0x0A; m.q=kp>0?std::clamp(q+error,lo[i%3],hi[i%3]):UNITREE_LEGGED_SDK::PosStopF;
                m.dq=0; m.Kp=kp*scale; m.Kd=kd*scale; m.tau=0;
            }
            RCLCPP_INFO_THROTTLE(logger_,*imu_node_->get_clock(),1000,
                "NATIVE PD: FR calf q=%.3f target=%.3f sent_q=%.3f kp=%.2f kd=%.2f tauEst=%.2f",
                position_[2],native_cmd_[0][2],command_.motorCmd[2].q,command_.motorCmd[2].Kp,command_.motorCmd[2].Kd,effort_[2]);
            if (!transmission_started_) log_motor_snapshot("First motor transmission");
            if (udp_->SetSend(command_) < 0 || udp_->Send() < 0)
            {
                transmission_fault_ = true;
                return Return::ERROR;
            }
            transmission_started_ = true;
            return Return::OK;
        }
        if (!active_ || !allow_udp_initialization_ || probe_finished_)
            return Return::OK;
        if (!udp_ || allow_actuation_)
            return Return::ERROR;

        const auto now = std::chrono::steady_clock::now();
        if (!probe_started_)
        {
            probe_started_ = true;
            probe_start_ = now;
            last_probe_send_ = now - std::chrono::milliseconds(2);
        }
        // Stop on first accepted feedback or after a short bounded test.
        if (state_received_ || now - probe_start_ >= std::chrono::seconds(1)
            || probe_packets_ >= 500)
        {
            probe_finished_ = true;
            RCLCPP_WARN(logger_, "Probe stopped: %u packets; feedback=%s. No automatic retry.",
                probe_packets_, state_received_ ? "yes" : "no");
            return Return::OK;
        }
        if (now - last_probe_send_ < std::chrono::milliseconds(2))
            return Return::OK;
        // SDK default LowCmd, NOT a motion-free handshake. Never copy effort commands.
        if (udp_->SetSend(command_) < 0 || udp_->Send() < 0)
        {
            probe_finished_ = true;
            RCLCPP_ERROR(logger_, "Probe send failed; transmission disabled.");
            return Return::ERROR;
        }
        last_probe_send_ = now;
        ++probe_packets_;
        return Return::OK;
    }

private:

    void start_receiver()
    {
        if (receiver_thread_.joinable() || !udp_)
            return;
        receiver_stop_.store(false, std::memory_order_release);
        receiver_thread_ = std::thread([this]() {
            while (!receiver_stop_.load(std::memory_order_acquire))
            {
                const auto before = udp_->udpState.RecvCount;
                errno = 0;
                const int result = udp_->Recv();
                const int receive_errno = errno;
                const auto after = udp_->udpState.RecvCount;

                rx_last_result_.store(result, std::memory_order_relaxed);
                if (result < 0 && receive_errno != 0)
                    rx_last_errno_.store(receive_errno, std::memory_order_relaxed);
                else if (result >= 0)
                    rx_last_errno_.store(0, std::memory_order_relaxed);

                rx_total_count_.store(udp_->udpState.TotalCount, std::memory_order_relaxed);
                rx_recv_count_.store(after, std::memory_order_relaxed);
                rx_flag_errors_.store(udp_->udpState.FlagError, std::memory_order_relaxed);
                rx_crc_errors_.store(udp_->udpState.RecvCRCError, std::memory_order_relaxed);
                rx_lost_packets_.store(udp_->udpState.RecvLoseError, std::memory_order_relaxed);
                rx_accessible_.store(udp_->accessible, std::memory_order_release);
                if (result >= 0 && after > before)
                    rx_generation_.fetch_add(1, std::memory_order_release);
                else
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
    }

    void stop_receiver()
    {
        receiver_stop_.store(true, std::memory_order_release);
        if (receiver_thread_.joinable())
            receiver_thread_.join();
    }

    // Suspended commissioning only: request zero torque, not active damping.
    bool send_zero_torque()
    {
        previous_tau_.fill(0.0);
        if (!udp_) return false;
        for (std::size_t i = 0; i < kJoints; ++i)
        {
            auto &motor = command_.motorCmd[i];
            motor.mode = 0x0A;
            motor.q = UNITREE_LEGGED_SDK::PosStopF;
            motor.dq = UNITREE_LEGGED_SDK::VelStopF;
            motor.Kp = 0.0f;
            motor.Kd = 0.0f;
            motor.tau = 0.0f;
        }
        return udp_->SetSend(command_) >= 0 && udp_->Send() >= 0;
    }

    static constexpr double kTorqueSlewRate = 0.5;
    std::array<double, kJoints> previous_tau_{};

    void log_motor_snapshot(const char *reason)
    {
        RCLCPP_WARN(logger_, "%s: tick=%u BMS_status=%u current_mA=%d",
            reason, state_.tick, static_cast<unsigned>(state_.bms.bms_status),
            state_.bms.current);
        for (std::size_t i = 0; i < kJoints; ++i)
        {
            const auto &motor = state_.motorState[i];
            RCLCPP_WARN(logger_,
                "%s mode=%u q=%.6f dq=%.6f tau_est=%.6f target_tau=%.6f temperature=%d",
                kMotorOrder[i], static_cast<unsigned>(motor.mode), motor.q, motor.dq,
                motor.tauEst, command_.motorCmd[i].tau, static_cast<int>(motor.temperature));
        }
    }

    // ==========================================
    // INVALIDATE STALE OR MISSING FEEDBACK
    // ==========================================

    void invalidate_feedback()
    {
        const double nan =
            std::numeric_limits<double>::quiet_NaN();

        position_.fill(nan);

        velocity_.fill(nan);

        effort_.fill(nan);

        state_received_ = false;

        last_state_time_ =
            std::chrono::steady_clock::time_point{};
    }

    // ==========================================
    // IMU PUBLISHING
    // ==========================================

    void publish_imu(const rclcpp::Time &time)
    {
        const auto &imu = state_.imu;

        for (std::size_t i = 0; i < 4; ++i)
        {
            if (!std::isfinite(imu.quaternion[i]))
            {
                return;
            }
        }

        for (std::size_t i = 0; i < 3; ++i)
        {
            if (
                !std::isfinite(imu.gyroscope[i]) ||
                !std::isfinite(imu.accelerometer[i])
            )
            {
                return;
            }
        }

        const double norm = std::sqrt(
            imu.quaternion[0] * imu.quaternion[0] +
            imu.quaternion[1] * imu.quaternion[1] +
            imu.quaternion[2] * imu.quaternion[2] +
            imu.quaternion[3] * imu.quaternion[3]
        );

        if (!std::isfinite(norm) || norm < 1e-6)
        {
            return;
        }

        sensor_msgs::msg::Imu msg;

        msg.header.stamp = time;

        msg.header.frame_id = "imu_link";

        msg.orientation.w = imu.quaternion[0] / norm;
        msg.orientation.x = imu.quaternion[1] / norm;
        msg.orientation.y = imu.quaternion[2] / norm;
        msg.orientation.z = imu.quaternion[3] / norm;

        msg.angular_velocity.x = imu.gyroscope[0];
        msg.angular_velocity.y = imu.gyroscope[1];
        msg.angular_velocity.z = imu.gyroscope[2];

        msg.linear_acceleration.x = imu.accelerometer[0];
        msg.linear_acceleration.y = imu.accelerometer[1];
        msg.linear_acceleration.z = imu.accelerometer[2];

        imu_publisher_->publish(msg);
    }

    // ==========================================
    // MEMBER VARIABLES
    // ==========================================

    rclcpp::Logger logger_ =
        rclcpp::get_logger("Go1SdkSystem");

    std::string robot_ip_{"192.168.123.10"};

    uint16_t local_port_{8090};

    uint16_t target_port_{8007};

    double test_torque_limit_{0.5};
    bool allow_actuation_{false};
    bool allow_udp_initialization_{false};

    bool transmission_started_{false};
    bool transmission_fault_{false};
    bool active_{false};

    bool state_received_{false};
    bool ever_state_received_{false};

    std::thread receiver_thread_;
    std::atomic<bool> receiver_stop_{false};
    std::atomic<bool> rx_accessible_{false};
    std::atomic<int> rx_last_result_{-2};
    std::atomic<int> rx_last_errno_{0};
    std::atomic<std::uint64_t> rx_generation_{0};
    std::atomic<std::uint64_t> rx_total_count_{0};
    std::atomic<std::uint64_t> rx_recv_count_{0};
    std::atomic<std::uint64_t> rx_flag_errors_{0};
    std::atomic<std::uint64_t> rx_crc_errors_{0};
    std::atomic<std::uint64_t> rx_lost_packets_{0};
    std::uint64_t consumed_rx_generation_{0};
    unsigned reconnect_attempts_{0};
    std::chrono::steady_clock::time_point last_reconnect_attempt_{};

    bool probe_started_{false};
    bool probe_finished_{false};
    unsigned probe_packets_{0};
    std::chrono::steady_clock::time_point probe_start_{};
    std::chrono::steady_clock::time_point last_probe_send_{};

    std::chrono::steady_clock::time_point
        last_state_time_{};

    std::array<double, kJoints> position_{};

    std::array<double, kJoints> velocity_{};

    std::array<double, kJoints> effort_{};

    std::array<double, kJoints> command_effort_{};
    std::array<std::array<double,kJoints>,4> native_cmd_{};
    double gain_time_{0.0};

    UNITREE_LEGGED_SDK::LowCmd command_{};

    UNITREE_LEGGED_SDK::LowState state_{};

    std::unique_ptr<UNITREE_LEGGED_SDK::UDP> udp_;

    rclcpp::Node::SharedPtr imu_node_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr
        imu_publisher_;
};

}  // namespace go1_hardware

PLUGINLIB_EXPORT_CLASS(
    go1_hardware::Go1SdkSystem,
    hardware_interface::SystemInterface
)
