#ifndef ee_controller_HPP
#define ee_controller_HPP

#include <string>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "kinematics/kinematics.hpp"
#include "interfaces/msg/kinematics.hpp"
#include "geometry_msgs/msg/twist.hpp"
// #include "interfaces/msg/ee_velocity.hpp"
// #include "interfaces/msg/quintic.hpp"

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

        protected:
            virtual void setup_subscriptions() {};
            virtual void setup_publishers() {};

            virtual void control_loop(const rclcpp::Time& time, const rclcpp::Duration& period) {
                (void)time;
                (void)period;
            };

            std::vector<std::string> joint_names_;
            
            std::vector<double> thetas_;
            std::vector<double> ds_;
            std::vector<double> as_;
            std::vector<double> alphas_;
            std::vector<int64_t> vars_;

            std::vector<std::size_t> position_of_joint_;
            std::vector<std::size_t> velocity_of_joint_;

            kinematics::KinematicChain chain_;

            Eigen::VectorXd p0_j_, v0_j_;

            rclcpp::Publisher<interfaces::msg::Kinematics>::SharedPtr ee_state_pub_;
            std::unique_ptr<realtime_tools::RealtimePublisher<interfaces::msg::Kinematics>> rt_ee_state_pub_;
            
            // rclcpp::Subscription<interfaces::msg::EEVelocity>::SharedPtr ee_vel_sub_;
            // realtime_tools::RealtimeBuffer<interfaces::msg::EEVelocity> ee_vel_buf_;
    };
}; // namespace ee_controller

#endif