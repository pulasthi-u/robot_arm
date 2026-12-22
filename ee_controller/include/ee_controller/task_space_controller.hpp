#ifndef TASK_SPACE_CONTROLLER_HPP
#define TASK_SPACE_CONTROLLER_HPP

#include "ee_controller/ee_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "interfaces/msg/ee_velocity.hpp"
#include "interfaces/msg/quintic.hpp"

namespace task_space_controller {
    class TaskSpaceController : public ee_controller::EEController {
        protected:
            void setup_subscriptions() override;
            void control_loop(const rclcpp::Time& time, const rclcpp::Duration& period) override;

        private:
            double last_cmd_time_ = 0;

            rclcpp::Subscription<interfaces::msg::EEVelocity>::SharedPtr ee_vel_sub_;
            realtime_tools::RealtimeBuffer<interfaces::msg::EEVelocity> ee_vel_buf_;

            bool got_matrix_ = false;
            Eigen::Matrix<double, 6, 5> M_;
    };
} // namespace task_space_controller 

#endif