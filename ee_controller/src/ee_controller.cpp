#include <memory>
#include <string>
#include <Eigen/Dense>
#include <cmath>
#include <array>
#include "ee_controller/ee_controller.hpp"

void to_twist(const Eigen::VectorXd& v, geometry_msgs::msg::Twist& t) {
    t.linear.x = v(0); t.angular.x = v(3);
    t.linear.y = v(1); t.angular.y = v(4);
    t.linear.z = v(2); t.angular.z = v(5);
}

namespace ee_controller {
    EEController::EEController() :
        controller_interface::ControllerInterface(),
        chain_(6) {};
    
    controller_interface::CallbackReturn EEController::on_init() {
        // Declare parameters
        joint_names_ = auto_declare<std::vector<std::string>>("joints", {});

        thetas_ = auto_declare<std::vector<double>>("dh.theta", {});
        ds_ = auto_declare<std::vector<double>>("dh.d", {});
        as_ = auto_declare<std::vector<double>>("dh.a", {});
        alphas_ = auto_declare<std::vector<double>>("dh.alpha", {});
        vars_ = auto_declare<std::vector<int64_t>>("var", {});

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn EEController::on_configure(const rclcpp_lifecycle::State& previous_state) {
        // Read params and subscribe
        (void)previous_state;
        
        const auto node = get_node();

        joint_names_ = node->get_parameter("joints").as_string_array();
        thetas_ = node->get_parameter("dh.theta").as_double_array();
        ds_ = node->get_parameter("dh.d").as_double_array();
        as_ = node->get_parameter("dh.a").as_double_array();
        alphas_ = node->get_parameter("dh.alpha").as_double_array();
        vars_ = node->get_parameter("var").as_integer_array();

        for (std::size_t i = 0; i < 6; i++) {
            chain_.add_link(
                thetas_[i],
                ds_[i],
                as_[i],
                alphas_[i],
                static_cast<char>(vars_[i])
            );
        }

        ee_state_pub_ = get_node()->create_publisher<interfaces::msg::Kinematics>(
            "/ee_state", 10
        );
        rt_ee_state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<interfaces::msg::Kinematics>>(ee_state_pub_);

        ee_vel_sub_ = get_node()->create_subscription<interfaces::msg::VelocityPolynomial>(
            "/ee_target_velocity",
            rclcpp::SensorDataQoS(),
            [this](const interfaces::msg::VelocityPolynomial::SharedPtr msg) {
                RCLCPP_INFO(get_node()->get_logger(), "got a vel cmd on this topic");
                ee_vel_buf_.writeFromNonRT(*msg);
                last_time_ = 0;
            }
        );

        return controller_interface::CallbackReturn::SUCCESS;
    };

    controller_interface::InterfaceConfiguration EEController::state_interface_configuration() const {
        // Specify what state interfaces need to be accessed

        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

        for (std::size_t i = 0; i < 6; i++) {
            const auto &joint_name = joint_names_[i];
            config.names.push_back(joint_name + "/position");
            config.names.push_back(joint_name + "/velocity");
        };

        return config;
    };

    controller_interface::InterfaceConfiguration EEController::command_interface_configuration() const {
        // Specify what command interfaces need to be commanded

        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

        for (std::size_t i = 0; i < 6; i++) {
            const auto &joint_name = joint_names_[i];
            config.names.push_back(joint_name + "/velocity");
        };

        return config;
    };

    controller_interface::CallbackReturn EEController::on_activate(const rclcpp_lifecycle::State& previous_state) {
        (void)previous_state;

        std::size_t num_interfaces = state_interfaces_.size();
        position_of_joint_.resize(num_interfaces / 2, 0);
        velocity_of_joint_.resize(num_interfaces / 2, 0);

        for (std::size_t i = 0; i < num_interfaces; i++) {
            const auto& state_interface = state_interfaces_[i];

            const std::string& joint_name = state_interface.get_name();
            const std::string& interface_name = state_interface.get_interface_name();

            std::size_t index = static_cast<std::size_t>(joint_name[5] - '0' - 1);
            
            if (interface_name == "position") {
                position_of_joint_[index] = i;
                RCLCPP_INFO(get_node()->get_logger(), "pos if of %s is at idx %d", joint_name.c_str(), (int)i);
            } else if (interface_name == "velocity") {
                velocity_of_joint_[index] = i;
                RCLCPP_INFO(get_node()->get_logger(), "vel if of %s is at idx %d", joint_name.c_str(), (int)i);
            }
        }

        return controller_interface::CallbackReturn::SUCCESS;        
    };

    controller_interface::return_type EEController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
        // Evaluate what the EE's velocity should be at this time step, compute required joint velocities to achieve it, and command it.
        // Provide feedback to topic maybe?
        (void)time;
        (void)period;
        const double max_vel = 0.5;

        Eigen::VectorXd v0_j(6);

        for (std::size_t i = 0; i < 6; i++) {
            chain_.link_transforms[i].update(state_interfaces_[position_of_joint_[i]].get_value());
            v0_j(i) = state_interfaces_[velocity_of_joint_[i]].get_value();
        }

        kinematics::HomogeneousMatrix P0 = chain_.get_matrix(6, 0);
        Eigen::VectorXd p0 = P0.get_pose();
        Eigen::VectorXd v0 = chain_.get_velocity(v0_j);

        // if (time.seconds() - last_time_ > 3) {
        //     last_time_ = time.seconds();
        //     multiplier_ *= -1;
        //     RCLCPP_INFO(get_node()->get_logger(), "flipping");
        // }

        Eigen::VectorXd v(6);
        // v << 0.0, 0.0, 0.06, 0.0, 0, 0.0;
        // v = v * multiplier_;
    
        const auto* msg = ee_vel_buf_.readFromRT();
        if (msg != nullptr) {
            if (last_time_ == 0) {
                last_time_ = time.seconds();     
            }
            
            const double t = time.seconds() - last_time_;
            
            if (t < msg->end_time) {
                RCLCPP_INFO(get_node()->get_logger(), "time is %.4f < %.4f", t, msg->end_time);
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

        Eigen::VectorXd q = chain_.joint_velocities_for(v);
        
        std::size_t j = 0;
        for (Eigen::Index i = 0; i < q.size(); ++i) {
            double val = std::clamp(q(i), -max_vel, max_vel);
            command_interfaces_[j].set_value(val);
            j++;
        }

        if (rt_ee_state_pub_) {
            interfaces::msg::Kinematics ee_state;

            geometry_msgs::msg::Twist p_twist;
            to_twist(p0, p_twist);
            ee_state.target_pose = p_twist;
            
            geometry_msgs::msg::Twist v_twist;
            to_twist(v0, v_twist);
            ee_state.target_velocity = v_twist;

            // For now publish current acceleration as 0
            geometry_msgs::msg::Twist a_twist;
            to_twist(Eigen::Matrix<double, 6, 1>::Zero(), a_twist);
            ee_state.target_acceleration = a_twist;
            
            rt_ee_state_pub_->tryPublish(ee_state);
        }

        return controller_interface::return_type::OK;
    };

}; // namespace ee_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(ee_controller::EEController, controller_interface::ControllerInterface)