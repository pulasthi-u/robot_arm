#ifndef TASK_SPACE_CONTROLLER_HPP
#define TASK_SPACE_CONTROLLER_HPP

#include "ee_controller/ee_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "kinematics/kinematics.hpp"
#include "interfaces/msg/kinematics.hpp"
#include "interfaces/msg/velocity_polynomial.hpp"
#include "interfaces/msg/quintic.hpp"

namespace task_space_controller {
    class TaskSpaceController : public ee_controller::EEController {
        protected:
            void setup_subscriptions() override;
            void control_loop(const rclcpp::Time& time, const rclcpp::Duration& period) override;

        private:
            double last_cmd_time_ = 0;

            rclcpp::Subscription<interfaces::msg::VelocityPolynomial>::SharedPtr ee_vel_sub_;
            realtime_tools::RealtimeBuffer<interfaces::msg::VelocityPolynomial> ee_vel_buf_;
    };
} // namespace task_space_controller 

#endif