#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <stdexcept>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "unitree_legged_sdk/unitree_legged_sdk.h"
#include "unitree_legged_sdk/go1_const.h"

namespace go1_hardware
{

class Go1SdkSystem final
    : public hardware_interface::SystemInterface
{
public:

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

        motor_side_pd_ = info_.joints[0].command_interfaces.size() == 5;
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

            const auto has_command = [&joint](const char *name){
                return std::any_of(joint.command_interfaces.begin(), joint.command_interfaces.end(),
                    [name](const auto &interface){ return interface.name == name; });
            };
            if (joint.command_interfaces.size() != (motor_side_pd_ ? 5u : 1u) ||
                !has_command("effort") || (motor_side_pd_ &&
                 (!has_command("position") || !has_command("velocity") ||
                  !has_command("kp") || !has_command("kd"))))
            {
                RCLCPP_ERROR(logger_, "Joint %s has incorrect command interfaces.", joint.name.c_str());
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

        invalidate_commands();

        active_ = true;
        // Probe is one-shot per plugin instance, including across reactivation.

        RCLCPP_INFO(
            logger_,
            "Go1 hardware interface activated."
        );

        RCLCPP_INFO(logger_, "Motor command mode: %s", motor_side_pd_ ? "impedance" : "effort");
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
        active_ = false;
        if (probe_started_) probe_finished_ = true;

        invalidate_commands();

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

        interfaces.reserve(kJoints * (motor_side_pd_ ? 5 : 1));

        for (std::size_t i = 0; i < kJoints; ++i)
        {
            interfaces.emplace_back(
                info_.joints[i].name,
                hardware_interface::HW_IF_EFFORT,
                &command_effort_[i]
            );
            if (motor_side_pd_)
            {
                interfaces.emplace_back(info_.joints[i].name, "position", &command_position_[i]);
                interfaces.emplace_back(info_.joints[i].name, "velocity", &command_velocity_[i]);
                interfaces.emplace_back(info_.joints[i].name, "kp", &command_kp_[i]);
                interfaces.emplace_back(info_.joints[i].name, "kd", &command_kd_[i]);
            }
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

        // Reception is independent of allow_actuation_.

        const auto previous_recv_count =
            udp_->udpState.RecvCount;

        const int received = udp_->Recv();

        const bool fresh_feedback =
            received >= 0 &&
            udp_->accessible &&
            udp_->udpState.RecvCount > previous_recv_count;

        const auto &stats = udp_->udpState;
        const auto ull = [](auto v)
        {
            return static_cast<unsigned long long>(v);
        };
        RCLCPP_INFO_THROTTLE(
            logger_, *imu_node_->get_clock(), 2000,
            "UDP diagnostics | Recv return: %d | Total: %llu | "
            "Sent: %llu | Received: %llu | Send errors: %llu | "
            "Flag errors: %llu | CRC errors: %llu | Lost packets: %llu | "
            "Accessible: %s",
            received, ull(stats.TotalCount), ull(stats.SendCount),
            ull(stats.RecvCount), ull(stats.SendError),
            ull(stats.FlagError), ull(stats.RecvCRCError),
            ull(stats.RecvLoseError),
            udp_->accessible ? "true" : "false"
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
        const rclcpp::Duration &) override
    {
        using Return = hardware_interface::return_type;
        if (active_ && imu_node_)
        {
            const bool valid = commands_finite();
            if (motor_side_pd_ && valid && state_received_ &&
                std::chrono::steady_clock::now() - last_state_time_ < std::chrono::milliseconds(100))
            {
                UNITREE_LEGGED_SDK::LowCmd preview = command_;
                if (prepare_impedance(preview))
                {
                    const auto &m = preview.motorCmd[0];
                    RCLCPP_INFO_THROTTLE(logger_, *imu_node_->get_clock(), 2000,
                        "Impedance preview FR hip: q=%.4f dq=%.4f Kp=%.4f Kd=%.4f tau_ff=%.4f | tx=%s",
                        m.q, m.dq, m.Kp, m.Kd, m.tau, allow_actuation_ ? "enabled" : "disabled");
                }
            }

            RCLCPP_INFO_THROTTLE(
                logger_, *imu_node_->get_clock(), 2000,
                "Controller input | Feedback: %s | Commands: %s | "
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
            const bool finite = commands_finite();
            if (transmission_fault_)
            {
                // A pre-transmission validation fault must never start motor output.
                if (motor_side_pd_ && !transmission_started_) return Return::OK;
                RCLCPP_ERROR_THROTTLE(logger_, *imu_node_->get_clock(), 2000,
                    "Fault latched: holding MCU damping, controller output ignored. "
                    "Stop the launch to release.");
                return hold_damping() ? Return::OK : Return::ERROR;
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
                    return hold_damping() ? Return::OK : Return::ERROR;
                }
                return Return::OK;
            }
            if (!udp_) return Return::ERROR;
            if (motor_side_pd_)
            {
                // Construct a complete packet first. Never transmit partial commands.
                auto next = command_;
                if (!prepare_impedance(next))
                {
                    transmission_fault_ = true;
                    RCLCPP_ERROR(logger_, "Impedance command rejected; fault latched. Use physical cutoff if needed.");
                    if (transmission_started_ && !hold_damping()) return Return::ERROR;
                    return Return::OK;
                }
                command_ = next;
            }
            else
            {
                constexpr std::array<double, 3> limits{23.7, 23.7, 35.55};
                for (std::size_t i = 0; i < kJoints; ++i)
                {
                    auto &motor = command_.motorCmd[i];
                    motor.mode = 0x0A;
                    motor.q = UNITREE_LEGGED_SDK::PosStopF;
                    motor.dq = UNITREE_LEGGED_SDK::VelStopF;
                    motor.Kp = 0.0;
                    motor.Kd = 0.0;
                    const double limit = std::min(test_torque_limit_, limits[i % 3]);
                    motor.tau = std::clamp(command_effort_[i], -limit, limit);
                }
            }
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
    void invalidate_commands()
    {
        const auto nan = std::numeric_limits<double>::quiet_NaN();
        command_effort_.fill(nan);
        command_position_.fill(nan);
        command_velocity_.fill(nan);
        command_kp_.fill(nan);
        command_kd_.fill(nan);
    }

    bool commands_finite() const
    {
        const auto finite = [](const auto &a){
            return std::all_of(a.begin(), a.end(), [](double v){ return std::isfinite(v); });
        };
        return finite(command_effort_) && (!motor_side_pd_ ||
            (finite(command_position_) && finite(command_velocity_) &&
             finite(command_kp_) && finite(command_kd_)));
    }

    bool prepare_impedance(UNITREE_LEGGED_SDK::LowCmd &next)
    {
        using namespace UNITREE_LEGGED_SDK;
        // Conservative intersection of SDK and existing URDF position limits.
        constexpr std::array<double, 3> lo{-0.863, go1_Thigh_min, go1_Calf_min};
        constexpr std::array<double, 3> hi{0.863, go1_Thigh_max, -0.888};
        constexpr std::array<double, 3> vmax{30.1, 30.1, 20.06};
        constexpr std::array<double, 3> limits{23.7, 23.7, 35.55};
        // Do not accept simulation-sized gains on the hardware path.
        constexpr std::array<double, 3> kpmax{60.0, 40.0, 80.0};
        constexpr std::array<double, 3> kdmax{5.0, 4.0, 7.0};
        if (!commands_finite() || !state_received_) return false;
        for (std::size_t i = 0; i < kJoints; ++i)
        {
            const auto j = i % 3;
            const double q = command_position_[i], dq = command_velocity_[i];
            const double kp = command_kp_[i], kd = command_kd_[i], ff = command_effort_[i];
            if (!std::isfinite(position_[i]) || !std::isfinite(velocity_[i]) ||
                kp < 0.0 || kd < 0.0 || kp > kpmax[j] || kd > kdmax[j] ||
                (kp > 0.0 && (q < lo[j] || q > hi[j])) || std::abs(dq) > vmax[j])
            {
                RCLCPP_ERROR_THROTTLE(logger_, *imu_node_->get_clock(), 2000,
                    "Rejected %s impedance target: q=%.4f dq=%.4f kp=%.4f kd=%.4f",
                    kMotorOrder[i], q, dq, kp, kd);
                return false;
            }
            // Independent hardware-side estimate; scale all three torque terms.
            // Actual MCU torque can differ as feedback changes between packets.
            const double demand = std::abs(kp * (q - position_[i])) +
                std::abs(kd * (dq - velocity_[i])) + std::abs(ff);
            const double limit = std::min(test_torque_limit_, limits[j]);
            if (!std::isfinite(demand)) return false;
            const double scale = demand > limit ? limit / demand : 1.0;
            auto &motor = next.motorCmd[i];
            motor.mode = 0x0A;
            motor.q = kp > 0.0 ? static_cast<float>(q) : PosStopF;
            motor.dq = kd > 0.0 ? static_cast<float>(dq) : VelStopF;
            motor.Kp = static_cast<float>(kp * scale);
            motor.Kd = static_cast<float>(kd * scale);
            motor.tau = static_cast<float>(ff * scale);
        }
        return true;
    }

    // Fault state: keep the MCU in damping (Kp = 0, Kd > 0, tau = 0) instead of going
    // silent. Same idea as unitree_guide's real-robot passive state (Kd = 3).
    bool hold_damping()
    {
        if (!udp_) return false;
        for (std::size_t i = 0; i < kJoints; ++i)
        {
            auto &motor = command_.motorCmd[i];
            motor.mode = 0x0A;
            motor.q = UNITREE_LEGGED_SDK::PosStopF;
            motor.dq = 0.0f;
            motor.Kp = 0.0f;
            motor.Kd = kFaultDampingKd;
            motor.tau = 0.0f;
        }
        return udp_->SetSend(command_) >= 0 && udp_->Send() >= 0;
    }

    static constexpr float kFaultDampingKd = 3.0f;

    void log_motor_snapshot(const char *reason)
    {
        RCLCPP_WARN(logger_, "%s: tick=%u BMS_status=%u current_mA=%d",
            reason, state_.tick, static_cast<unsigned>(state_.bms.bms_status),
            state_.bms.current);
        for (std::size_t i = 0; i < kJoints; ++i)
        {
            const auto &motor = state_.motorState[i];
            RCLCPP_WARN(logger_,
                "%s mode=%u q=%.6f dq=%.6f tau_est=%.6f target_q=%.6f target_dq=%.6f Kp=%.6f Kd=%.6f target_tau=%.6f temperature=%d",
                kMotorOrder[i], static_cast<unsigned>(motor.mode), motor.q, motor.dq,
                motor.tauEst, command_.motorCmd[i].q, command_.motorCmd[i].dq,
                command_.motorCmd[i].Kp, command_.motorCmd[i].Kd,
                command_.motorCmd[i].tau, static_cast<int>(motor.temperature));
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

    bool motor_side_pd_{false};
    std::array<double, kJoints> command_effort_{};
    std::array<double, kJoints> command_position_{}, command_velocity_{}, command_kp_{}, command_kd_{};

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
