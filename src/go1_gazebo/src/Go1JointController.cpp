#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <controller_interface/helpers.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace unitree_guide {

class Go1JointController : public controller_interface::ControllerInterface{
    using CallbackReturn = controller_interface::CallbackReturn;
    using ArrayMessage = std_msgs::msg::Float64MultiArray;
    static constexpr std::size_t jointCount = 12;
    static constexpr std::size_t fieldsPerJoint = 5;

    static constexpr std::array<const char *, jointCount> motorOrder{
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};

    struct Command{
        std::array<double, jointCount * fieldsPerJoint> targets{};
        int64_t received = 0;
    };

public:
    CallbackReturn on_init() override{
        auto_declare<std::vector<std::string>>("joints", {});
        auto_declare<bool>("invalid_command_is_nan", false);
        auto_declare<bool>("motor_side_pd", false);
        // Scale the commanded Kp/Kd before the servo law. 1.0 keeps Gazebo behavior.
        auto_declare<double>("kp_scale", 1.0);
        auto_declare<double>("kd_scale", 1.0);
        // Operating torque limit in Nm. 0 means "joint limits only" (Gazebo default).
        // kp_scale, kd_scale and torque_limit can be changed live with `ros2 param set`.
        auto_declare<double>("torque_limit", 0.0);
        return CallbackReturn::SUCCESS;
    }

    controller_interface::InterfaceConfiguration command_interface_configuration() const override{
        controller_interface::InterfaceConfiguration config{
            controller_interface::interface_configuration_type::INDIVIDUAL, {}};
        for(const auto &joint : _joints){
            config.names.push_back(joint + "/effort");
            if(_motorSidePd){
                for(const auto *field : {"position", "velocity", "kp", "kd"})
                    config.names.push_back(joint + "/" + field);
            }
        }
        return config;
    }

    controller_interface::InterfaceConfiguration state_interface_configuration() const override{
        controller_interface::InterfaceConfiguration config{
            controller_interface::interface_configuration_type::INDIVIDUAL, {}};
        for(const auto &joint : _joints){
            config.names.push_back(joint + "/position");
            config.names.push_back(joint + "/velocity");
        }
        return config;
    }

    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override{
        const auto node = get_node();
        _joints = node->get_parameter("joints").as_string_array();
        _invalidCommandIsNan = node->get_parameter("invalid_command_is_nan").as_bool();
        _motorSidePd = node->get_parameter("motor_side_pd").as_bool();
        if(_motorSidePd && !_invalidCommandIsNan){
            RCLCPP_ERROR(node->get_logger(), "Motor-side PD requires NaN invalid commands.");
            return CallbackReturn::ERROR;
        }
        const double kpScale = node->get_parameter("kp_scale").as_double();
        const double kdScale = node->get_parameter("kd_scale").as_double();
        const double torqueLimit = node->get_parameter("torque_limit").as_double();
        if(!validScale(kpScale) || !validScale(kdScale) || !validTorqueLimit(torqueLimit)){
            RCLCPP_ERROR(node->get_logger(),
                "kp_scale and kd_scale must be finite in [0, 1]; torque_limit finite in [0, 35.55].");
            return CallbackReturn::ERROR;
        }
        _kpScale.store(kpScale);
        _kdScale.store(kdScale);
        _torqueLimit.store(torqueLimit);
        RCLCPP_WARN(node->get_logger(),
            "Servo settings: kp_scale=%.3f kd_scale=%.3f torque_limit=%.3f Nm (0 = joint limits)",
            kpScale, kdScale, torqueLimit);
        _paramCallback = node->add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> &params){
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                for(const auto &param : params){
                    const auto &name = param.get_name();
                    if(name == "motor_side_pd" || (_motorSidePd && name == "invalid_command_is_nan")){
                        result.successful = false;
                        result.reason = "Restart controller to change command interfaces or fault policy.";
                        return result;
                    }
                    if(name != "kp_scale" && name != "kd_scale" && name != "torque_limit"){
                        continue;
                    }
                    if(param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE){
                        result.successful = false;
                        result.reason = name + " must be a double (write 1.0, not 1).";
                        return result;
                    }
                    const double value = param.as_double();
                    const bool ok = name == "torque_limit" ? validTorqueLimit(value) : validScale(value);
                    if(!ok){
                        result.successful = false;
                        result.reason = name + " is out of range.";
                        return result;
                    }
                }
                for(const auto &param : params){
                    const auto &name = param.get_name();
                    if(name == "kp_scale") _kpScale.store(param.as_double());
                    else if(name == "kd_scale") _kdScale.store(param.as_double());
                    else if(name == "torque_limit") _torqueLimit.store(param.as_double());
                }
                return result;
            });
        if(_joints.size() != jointCount){
            RCLCPP_ERROR(node->get_logger(), "The Go1 servo requires 12 joints in Unitree motor order.");
            return CallbackReturn::ERROR;
        }
        for(std::size_t i = 0; i < jointCount; ++i){
            if(_joints[i] != motorOrder[i]){
                RCLCPP_ERROR(node->get_logger(), "Joint %zu must be %s, got %s.",
                             i, motorOrder[i], _joints[i].c_str());
                return CallbackReturn::ERROR;
            }
        }
        _subscription = node->create_subscription<ArrayMessage>(
            "~/commands", 1, [this](const ArrayMessage &msg){
                Command command;
                if(msg.data.size() != command.targets.size() ||
                        !std::all_of(msg.data.begin(), msg.data.end(), [](double value){
                            return std::isfinite(value);
                        })){
                    if(_motorSidePd) _command.writeFromNonRT(Command{});
                    return;
                }
                std::copy(msg.data.begin(), msg.data.end(), command.targets.begin());
                command.received = get_node()->now().nanoseconds();
                _command.writeFromNonRT(command);
            });
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override{
        _effort.clear();
        for(auto &field : _impedance) field.clear();
        _position.clear();
        _velocity.clear();
        _command.writeFromNonRT(Command{});
        bool ordered = controller_interface::get_ordered_interfaces(
            command_interfaces_, _joints, "effort", _effort)
            && controller_interface::get_ordered_interfaces(
                state_interfaces_, _joints, "position", _position)
            && controller_interface::get_ordered_interfaces(
                state_interfaces_, _joints, "velocity", _velocity);
        if(_motorSidePd){
            for(std::size_t f = 0; f < _impedance.size(); ++f){
                ordered = controller_interface::get_ordered_interfaces(
                    command_interfaces_, _joints, impedanceFields[f], _impedance[f]) && ordered;
            }
            if(ordered) ordered = invalidateImpedance();
        }
        return ordered ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
    }

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override{
        if(_motorSidePd) return invalidateImpedance() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
        bool released = true;
        for(auto &joint : _effort){
            if(!joint.get().set_value(inactiveEffort())) released = false;
        }
        return released ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
    }

    controller_interface::return_type update(
        const rclcpp::Time &time, const rclcpp::Duration &) override{
        const auto &command = *_command.readFromRT();
        constexpr int64_t timeout = 100000000; // 100 ms of simulation time
        const bool current = command.received > 0
            && std::abs(time.nanoseconds() - command.received) < timeout;
        // Go1 URDF effort limits in hip, thigh, calf order.
        constexpr std::array<double, 3> limits{23.7, 23.7, 35.55};
        const double kpScale = _kpScale.load(std::memory_order_relaxed);
        const double kdScale = _kdScale.load(std::memory_order_relaxed);
        const double userLimit = _torqueLimit.load(std::memory_order_relaxed);

        if(_motorSidePd){
            // Keep all five fields; use a host-side estimate only to reduce gains
            // and feedforward within the existing operating limit. This is NOT
            // a hard bound on MCU torque between host feedback samples.
            if(!current){
                (void)invalidateImpedance();
                return controller_interface::return_type::OK;
            }
            std::array<std::array<double, fieldsPerJoint>, jointCount> out{};
            for(std::size_t i = 0; i < jointCount; ++i){
                const auto q = _position[i].get().get_optional();
                const auto dq = _velocity[i].get().get_optional();
                const double *target = command.targets.data() + i * fieldsPerJoint;
                if(!q || !dq || !std::isfinite(*q) || !std::isfinite(*dq) ||
                   target[2] < 0.0 || target[3] < 0.0){
                    (void)invalidateImpedance();
                    return controller_interface::return_type::OK;
                }
                const double kp = kpScale * target[2], kd = kdScale * target[3];
                const double demand = std::abs(kp * (target[0] - *q)) +
                    std::abs(kd * (target[1] - *dq)) + std::abs(target[4]);
                const double limit = userLimit > 0.0 ? std::min(limits[i % 3], userLimit) : limits[i % 3];
                if(!std::isfinite(demand)){
                    (void)invalidateImpedance();
                    return controller_interface::return_type::OK;
                }
                const double scale = demand > limit ? limit / demand : 1.0;
                out[i] = {target[0], target[1], kp * scale, kd * scale, target[4] * scale};
            }
            bool ok = true;
            for(std::size_t i = 0; i < jointCount; ++i){
                for(std::size_t f = 0; f < _impedance.size(); ++f)
                    if(!_impedance[f][i].get().set_value(out[i][f])) ok = false;
                if(!_effort[i].get().set_value(out[i][4])) ok = false;
            }
            if(!ok) (void)invalidateImpedance();
            return controller_interface::return_type::OK;
        }

        for(std::size_t i = 0; i < jointCount; ++i){
            const auto q = _position[i].get().get_optional();
            const auto dq = _velocity[i].get().get_optional();
            double effort = inactiveEffort();
            if(current && q && dq && std::isfinite(*q) && std::isfinite(*dq)){
                // Unitree's servo law evaluated on the current Gazebo physics step.
                const double *target = command.targets.data() + i * fieldsPerJoint;
                const double torque = target[4] + kpScale * target[2] * (target[0] - *q)
                    + kdScale * target[3] * (target[1] - *dq);
                double limit = limits[i % limits.size()];
                if(userLimit > 0.0){
                    limit = std::min(limit, userLimit);
                }
                if(std::isfinite(torque)){
                    effort = std::clamp(torque, -limit, limit);
                }
            }
            (void)_effort[i].get().set_value(effort);
        }
        return controller_interface::return_type::OK;
    }

private:
    bool invalidateImpedance(){
        bool ok = true;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        for(auto &joint : _effort) if(!joint.get().set_value(nan)) ok = false;
        for(auto &field : _impedance)
            for(auto &joint : field) if(!joint.get().set_value(nan)) ok = false;
        return ok;
    }
    bool _motorSidePd{false};
    static constexpr std::array<const char *, 4> impedanceFields{"position", "velocity", "kp", "kd"};
    std::array<std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>, 4> _impedance;

    double inactiveEffort() const{
        return _invalidCommandIsNan ? std::numeric_limits<double>::quiet_NaN() : 0.0;
    }

    bool _invalidCommandIsNan{false};
    static bool validScale(double value){
        return std::isfinite(value) && value >= 0.0 && value <= 1.0;
    }
    static bool validTorqueLimit(double value){
        return std::isfinite(value) && value >= 0.0 && value <= 35.55;
    }

    std::atomic<double> _kpScale{1.0};
    std::atomic<double> _kdScale{1.0};
    std::atomic<double> _torqueLimit{0.0};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr _paramCallback;
    std::vector<std::string> _joints;
    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> _effort;
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> _position, _velocity;
    realtime_tools::RealtimeBuffer<Command> _command{Command{}};
    rclcpp::Subscription<ArrayMessage>::SharedPtr _subscription;
};

}  // namespace unitree_guide

PLUGINLIB_EXPORT_CLASS(unitree_guide::Go1JointController, controller_interface::ControllerInterface)
