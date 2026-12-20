#ifndef KINEMATICS_HPP
#define KINEMATICS_HPP

#include <Eigen/Dense>

namespace kinematics {
    class HomogeneousMatrix {
        public:
            static constexpr double epsilon = 1e-6;

            HomogeneousMatrix() : R(Eigen::Matrix<double, 3, 3>::Identity()), t(Eigen::Matrix<double, 3, 1>::Zero()) {};
            HomogeneousMatrix(const Eigen::Matrix<double, 3, 3>& R, const Eigen::Matrix<double, 3, 1>& t);

            Eigen::VectorXd get_pose();
            Eigen::Vector3d get_rpy();

            HomogeneousMatrix operator*(const HomogeneousMatrix& H) const;

            Eigen::Matrix<double, 3, 3> R;
            Eigen::Matrix<double, 3, 1> t;
    };

    class LinkTransform {
        public:
            static constexpr char REVOLUTE = 0;
            static constexpr char PRISMATIC = 1;
            static constexpr char FIXED = 2;

            LinkTransform(double theta, double d, double a, double alpha, char joint_type);

            void update(double joint_variable);

            HomogeneousMatrix H;
            double theta, d, a, alpha;
            char joint_type;
        
        private:
            HomogeneousMatrix H_;
    };

    class KinematicChain {
        public:
            KinematicChain(std::size_t num_links) : num_links(num_links) {};

            void add_link(double theta, double d, double a, double alpha, char variable);
            HomogeneousMatrix get_matrix(std::size_t of, std::size_t wrt);
            
            void update_transforms(std::vector<double> joint_variables);

            Eigen::Matrix<double, 6, Eigen::Dynamic> get_ee_jacobian();

            Eigen::VectorXd get_ee_velocity(Eigen::VectorXd joint_velocities);
            Eigen::VectorXd joint_velocities_for(Eigen::VectorXd twist);

            std::size_t num_links;
            std::vector<LinkTransform> link_transforms;      
    };
} // namespace kinematics


#endif