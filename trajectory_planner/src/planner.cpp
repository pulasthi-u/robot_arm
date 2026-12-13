#include "planner.hpp"
#include <cmath>
#include <array>

void set_quintic(interfaces::msg::Quintic& quintic, Eigen::Matrix<double, 6, 6>& matrix, int col) {
    quintic.a = matrix(0, col);
    quintic.b = matrix(1, col);
    quintic.c = matrix(2, col);
    quintic.d = matrix(3, col);
    quintic.e = matrix(4, col);
    quintic.f = matrix(5, col);
}

namespace planner {
    Planner::Planner() : Node("planner") {
        server_ = this->create_service<interfaces::srv::EETarget>(
            "trajectory_server",
            [this](
                const std::shared_ptr<interfaces::srv::EETarget::Request> request,
                const std::shared_ptr<interfaces::srv::EETarget::Response> response
            ) {
                const double& ti = request->start_time;
                const double& tf = request->end_time;

                const auto& desired = request->desired;

                Eigen::Matrix<double, 6, 6> coefficients = this->compute_trajectory(ti, tf, desired);

                interfaces::msg::VelocityPolynomial ee_velocity;
                
                set_quintic(ee_velocity.v_x, coefficients, 0);
                set_quintic(ee_velocity.v_y, coefficients, 1);
                set_quintic(ee_velocity.v_z, coefficients, 2);
                set_quintic(ee_velocity.w_x, coefficients, 3);
                set_quintic(ee_velocity.w_y, coefficients, 4);
                set_quintic(ee_velocity.w_z, coefficients, 5);

                ee_velocity.end_time = tf;

                velocity_pub_->publish(ee_velocity);

                response->success = true;
            }
        );

        current_state_sub_ = this->create_subscription<interfaces::msg::Kinematics>(
            "/ee_state",
            rclcpp::SensorDataQoS(),
            [this](const interfaces::msg::Kinematics::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(lock_);
                this->pi_ = msg->target_pose;
                this->vi_ = msg->target_velocity;
                this->ai_ = msg->target_acceleration;
            }
        );

        velocity_pub_ = this->create_publisher<interfaces::msg::VelocityPolynomial>(
            "/ee_target_velocity", 10
        );
    }

    Eigen::Matrix<double, 6, 6> Planner::compute_trajectory(
        double ti, double tf,
        const interfaces::msg::Kinematics& desired
    ) {
        const geometry_msgs::msg::Twist pf = desired.target_pose;
        const geometry_msgs::msg::Twist vf = desired.target_velocity;
        const geometry_msgs::msg::Twist af = desired.target_acceleration;

        RCLCPP_INFO(this->get_logger(), "asked to go from %.4f, %.4f, %.4f to %.4f, %.4f, %.4f", pi_.linear.x, pi_.linear.y, pi_.linear.z, pf.linear.x, pf.linear.y, pf.linear.z);

        Eigen::Matrix<double, 6, 6> Y;
        Y << pi_.linear.x, pi_.linear.y, pi_.linear.z, pi_.angular.x, pi_.angular.y, pi_.angular.z,
              pf.linear.x, pf.linear.y,  pf.linear.z,  pf.angular.x,  pf.angular.y,   pf.angular.z,
             vi_.linear.x, vi_.linear.y, vi_.linear.z, vi_.angular.x, vi_.angular.y, vi_.angular.z,
              vf.linear.x, vf.linear.y,  vf.linear.z,  vf.angular.x,  vf.angular.y,   vf.angular.z,
             ai_.linear.x, ai_.linear.y, ai_.linear.z, ai_.angular.x, ai_.angular.y, ai_.angular.z,
              af.linear.x, af.linear.y,  af.linear.z,  af.angular.x,  af.angular.y,   af.angular.z;

        const std::array<double, 4> ti_pwr = {
            std::pow(ti, 5), std::pow(ti, 4), std::pow(ti, 3), std::pow(ti, 2)
        };
        const std::array<double, 4> tf_pwr = {
            std::pow(tf, 5), std::pow(tf, 4), std::pow(tf, 3), std::pow(tf, 2)
        };

        Eigen::Matrix<double, 6, 6> A;
        A << ti_pwr[0],   ti_pwr[1],    ti_pwr[2],    ti_pwr[3],   ti, 1,
             tf_pwr[0],   tf_pwr[1],    tf_pwr[2],    tf_pwr[3],   tf, 1,
                     0, 5*ti_pwr[1],  4*ti_pwr[2],  3*ti_pwr[3], 2*ti, 1,
                     0, 5*tf_pwr[1],  4*tf_pwr[2],  3*tf_pwr[3], 2*tf, 1, 
                     0,           0, 20*ti_pwr[2], 12*ti_pwr[3], 6*ti, 2,
                     0,           0, 20*tf_pwr[2], 12*tf_pwr[3], 6*tf, 2;

        Eigen::Matrix<double, 6, 6> X;
        X = A.partialPivLu().solve(Y);

        return X;
    }
} // namespace planner

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<planner::Planner>());
    rclcpp::shutdown();
    
    return 0;
}

// {
//     start_time: 1,
//     end_time: 1500,
//     desired: {
//         target_pose: {
//             linear: { x: 2, y: 3, z: 0 },
//             angular: { x: 0, y: 0, z: 0 }
//         },
//         target_velocity: {
//             linear: { x: 0, y: 0, z: 0 },
//             angular: { x: 0, y: 0, z: 0 }
//         },
//         target_acceleration: {
//             linear: { x: 0, y: 0, z: 0 },
//             angular: { x: 0, y: 0, z: 0 }
//         }
//     }
// }