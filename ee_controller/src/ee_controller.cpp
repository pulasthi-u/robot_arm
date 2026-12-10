#include <memory>

#include "ee_controller/ee_controller.hpp"

namespace ee_controller {
    EEController::EEController() : controller_interface::ControllerInterface() {};
    
    controller_interface::CallbackReturn EEController::on_init() {
        // Declare parameters
        

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn EEController::on_configure(const rclcpp_lifecycle::State& previous_state) {
        // Subscribe

        return controller_interface::CallbackReturn::SUCCESS;
    };

    controller_interface::InterfaceConfiguration EEController::state_interface_configuration() {
        // Specify what state interfaces need to be accessed
    };

    controller_interface::InterfaceConfiguration EEController::command_interface_configuration() {
        // Specify what command interfaces need to be commanded
    };

    controller_interface::CallbackReturn EEController::on_activate(const rclcpp_lifecycle::State& previous_state) {


        return controller_interface::CallbackReturn::SUCCESS;        
    };

    controller_interface::return_type EEController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
        // Evaluate what the EE's velocity should be at this time step, compute required joint velocities to achieve it, and command it.
        // Provide feedback to topic maybe?
        

        return controller_interface::CallbackReturn::SUCCESS;
    };

}; // namespace ee_controller
