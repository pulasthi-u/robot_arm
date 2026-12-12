#include <memory>
#include <string>
#include <Eigen/Dense>
#include "ee_controller/ee_controller.hpp"

namespace ee_controller {
    EEController::EEController() :
        controller_interface::ControllerInterface(),
        chain_(6) {};
    
    controller_interface::CallbackReturn EEController::on_init() {
        // Declare parameters
        joint_names_ = auto_declare<std::vector<std::string>>("joints", {});

        thetas_ = auto_declare<std::vector<double>>("dh.theta", {});
        ds_ = auto_declare<std::vector<double>>("dh.d", {});
        as_ = auto_declare<std::vector<double>>("dh.a", {});
        alphas_ = auto_declare<std::vector<double>>("dh.alpha", {});
        vars_ = auto_declare<std::vector<int64_t>>("var", {});

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn EEController::on_configure(const rclcpp_lifecycle::State& previous_state) {
        // Read params and subscribe
        (void)previous_state;
        
        const auto node = get_node();

        joint_names_ = node->get_parameter("joints").as_string_array();
        thetas_ = node->get_parameter("dh.theta").as_double_array();
        ds_ = node->get_parameter("dh.d").as_double_array();
        as_ = node->get_parameter("dh.a").as_double_array();
        alphas_ = node->get_parameter("dh.alpha").as_double_array();
        vars_ = node->get_parameter("var").as_integer_array();

        for (std::size_t i = 0; i < 6; i++) {
            chain_.add_link(
                thetas_[i],
                ds_[i],
                as_[i],
                alphas_[i],
                static_cast<char>(vars_[i])
            );
        }

        return controller_interface::CallbackReturn::SUCCESS;
    };

    controller_interface::InterfaceConfiguration EEController::state_interface_configuration() const {
        // Specify what state interfaces need to be accessed

        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

        for (std::size_t i = 0; i < 6; i++) {
            const auto &joint_name = joint_names_[i];
            config.names.push_back(joint_name + "/position");
        };

        return config;
    };

    controller_interface::InterfaceConfiguration EEController::command_interface_configuration() const {
        // Specify what command interfaces need to be commanded

        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

        for (std::size_t i = 0; i < 6; i++) {
            const auto &joint_name = joint_names_[i];
            config.names.push_back(joint_name + "/velocity");
            // RCLCPP_INFO(get_node()->get_logger(), "added %s/velocity", joint_name.c_str());
        };

        return config;
    };

    controller_interface::CallbackReturn EEController::on_activate(const rclcpp_lifecycle::State& previous_state) {
        (void)previous_state;

        for (std::size_t i = 0; i < 6; i++) {
            RCLCPP_INFO(get_node()->get_logger(), "state of %s is %.4f", joint_names_[i].c_str(), state_interfaces_[i].get_value());
            chain_.link_transforms[i].update(state_interfaces_[i].get_value());
        }

        return controller_interface::CallbackReturn::SUCCESS;        
    };

    controller_interface::return_type EEController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
        // Evaluate what the EE's velocity should be at this time step, compute required joint velocities to achieve it, and command it.
        // Provide feedback to topic maybe?
        (void)time;
        (void)period;
        const double max_vel = 0.5;

        for (std::size_t i = 0; i < 6; i++) {
            chain_.link_transforms[i].update(state_interfaces_[i].get_value());
        }

        if (time.seconds() - last_time_ > 3) {
            last_time_ = time.seconds();
            multiplier_ *= -1;
            RCLCPP_INFO(get_node()->get_logger(), "flipping");
        }
        Eigen::VectorXd v(6);
        v << 0.05, 0.00, 0.05, 0.1, 0, 0.0;
        v = v * multiplier_;

        Eigen::VectorXd q = chain_.joint_velocities_for(v);
        
        std::size_t j = 0;
        for (Eigen::Index i = 0; i < q.size(); ++i) {
            double val = std::clamp(q(i), -max_vel, max_vel);
            command_interfaces_[j].set_value(val);
            j++;
        }

        return controller_interface::return_type::OK;
    };

}; // namespace ee_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(ee_controller::EEController, controller_interface::ControllerInterface)