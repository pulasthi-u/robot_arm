#ifndef task_space_controller_HPP
#define task_space_controller_HPP

#include <string>

#include "controller_interface/controller_interface.hpp"
// #include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "kinematics/kinematics.hpp"
#include "interfaces/msg/kinematics.hpp"
#include "interfaces/msg/velocity_polynomial.hpp"
#include "interfaces/msg/quintic.hpp"

namespace task_space_controller {
    class TaskSpaceController : public controller_interface::ControllerInterface {
        public:
            TaskSpaceController();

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

            std::vector<std::size_t> position_of_joint_;
            std::vector<std::size_t> velocity_of_joint_;
            
            double last_cmd_time_ = 0;

            rclcpp::Publisher<interfaces::msg::Kinematics>::SharedPtr ee_state_pub_;
            std::unique_ptr<realtime_tools::RealtimePublisher<interfaces::msg::Kinematics>> rt_ee_state_pub_;
            
            rclcpp::Subscription<interfaces::msg::VelocityPolynomial>::SharedPtr ee_vel_sub_;
            realtime_tools::RealtimeBuffer<interfaces::msg::VelocityPolynomial> ee_vel_buf_;
    };
}; // namespace task_space_controller

#endif