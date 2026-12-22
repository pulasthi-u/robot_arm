#ifndef JOINT_SPACE_CONTROLLER_HPP
#define JOINT_SPACE_CONTROLLER_HPP

#include "ee_controller/ee_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "interfaces/msg/joint_velocity.hpp"
#include "interfaces/msg/quintic.hpp"

namespace joint_space_controller {
    class JointSpaceController : public ee_controller::EEController {
        protected:
            void setup_subscriptions() override;
            void control_loop(const rclcpp::Time& time, const rclcpp::Duration& period) override;

        private:
            double last_cmd_time_ = 0;

            rclcpp::Subscription<interfaces::msg::JointVelocity>::SharedPtr joint_vel_sub_;
            realtime_tools::RealtimeBuffer<interfaces::msg::JointVelocity> joint_vel_buf_;
    };
} // namespace joint_space_controller

#endif