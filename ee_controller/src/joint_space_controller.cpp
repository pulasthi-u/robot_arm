#include "ee_controller/joint_space_controller.hpp"

namespace joint_space_controller {
    void JointSpaceController::setup_subscriptions() {
        joint_vel_sub_ = get_node()->create_subscription<interfaces::msg::JointVelocity>(
            "/target_joint_velocity",
            rclcpp::SensorDataQoS(),
            [this](const interfaces::msg::JointVelocity::SharedPtr msg) {
                RCLCPP_INFO(get_node()->get_logger(), "got a vel cmd on this topic");
                joint_vel_buf_.writeFromNonRT(*msg);
                last_cmd_time_ = 0;

                
            }
        );
    }

    void JointSpaceController::control_loop(const rclcpp::Time& time, const rclcpp::Duration& period) {
        (void)period;

        const auto* msg = joint_vel_buf_.readFromRT();

        Eigen::VectorXd v(6);

        if (msg != nullptr) {
            if (last_cmd_time_ == 0) {
                last_cmd_time_ = time.seconds();
            }

            auto quintics = msg->joints;
            
            const double t = time.seconds() - last_cmd_time_;
            
            if (t < msg->duration) {
                Eigen::Matrix<double, 6, 5> M;
                M << 5*msg->v_x.a, 4*msg->v_x.b, 3*msg->v_x.c, 2*msg->v_x.d, msg->v_x.e,
                     5*msg->v_y.a, 4*msg->v_y.b, 3*msg->v_y.c, 2*msg->v_y.d, msg->v_y.e,
                     5*msg->v_z.a, 4*msg->v_z.b, 3*msg->v_z.c, 2*msg->v_z.d, msg->v_z.e,
                     5*msg->w_x.a, 4*msg->w_x.b, 3*msg->w_x.c, 2*msg->w_x.d, msg->w_x.e,
                     5*msg->w_y.a, 4*msg->w_y.b, 3*msg->w_y.c, 2*msg->w_y.d, msg->w_y.e,
                     5*msg->w_z.a, 4*msg->w_z.b, 3*msg->w_z.c, 2*msg->w_z.d, msg->w_z.e;
                Eigen::Matrix<double, 5, 1> T;
                T << std::pow(t, 4), std::pow(t, 3), std::pow(t, 2), t, 1;

                v = M * T;
            } else {
                v << 0.0, 0.0, 0.0, 0.0, 0, 0.0;
            }
        }
        
        std::size_t j = 0;
        for (Eigen::Index i = 0; i < q.size(); ++i) {
            double val = q(i) + 0.35 * (pf_j_(i) - p0_j_(i));
            command_interfaces_[j].set_value(val);
            j++;
        }
    }
}; // namespace task_space_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(joint_space_controller::JointSpaceController, controller_interface::ControllerInterface)