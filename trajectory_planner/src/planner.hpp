#ifndef PLANNER_HPP
#define PLANNER_HPP

#include "rclcpp/rclcpp.hpp"
#include "interfaces/srv/ee_target.hpp"
#include "interfaces/msg/kinematics.hpp"
#include "interfaces/msg/velocity_polynomial.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <Eigen/Dense>
#include <memory>
#include <mutex>

namespace planner {
    class Planner : public rclcpp::Node {
        public:
            Planner();

            Eigen::Matrix<double, 6, 6> compute_trajectory(
                double ti, double tf,
                const interfaces::msg::Kinematics& desired
            );

        private:
            rclcpp::Service<interfaces::srv::EETarget>::SharedPtr server_;
            rclcpp::Subscription<interfaces::msg::Kinematics>::SharedPtr current_state_sub_;
            rclcpp::Publisher<interfaces::msg::VelocityPolynomial>::SharedPtr velocity_pub_;

            geometry_msgs::msg::Twist pi_, vi_, ai_;

            std::mutex lock_;

    };
} // namespace planner


#endif