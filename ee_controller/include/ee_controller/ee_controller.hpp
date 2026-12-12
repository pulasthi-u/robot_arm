#ifndef EE_CONTROLLER_HPP
#define EE_CONTROLLER_HPP

#include <string>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "kinematics/kinematics.hpp"

namespace ee_controller {
    class EEController : public controller_interface::ControllerInterface {
        public:
            EEController();

            controller_interface::CallbackReturn on_init() override;
            controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&previous_state) override;

            controller_interface::InterfaceConfiguration state_interface_configuration() const override;
            controller_interface::InterfaceConfiguration command_interface_configuration() const override;

            controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

            controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

        private:
            kinematics::KinematicChain chain_;

            std::vector<std::string> joint_names_;
            
            std::vector<double> thetas_;
            std::vector<double> ds_;
            std::vector<double> as_;
            std::vector<double> alphas_;
            std::vector<int64_t> vars_;
            
            double last_time_;
            double multiplier_ = 1;
    };
}; // namespace ee_controller

#endif