#ifndef KINEMATICS_HPP
#define KINEMATICS_HPP

#include <Eigen/Dense>

namespace kinematics {
    class HomogeneousMatrix {
        public:
            HomogeneousMatrix() : R(Eigen::Matrix<double, 3, 3>::Identity()), t(Eigen::Matrix<double, 3, 1>::Zero()) {};
            HomogeneousMatrix(const Eigen::Matrix<double, 3, 3>& R, const Eigen::Matrix<double, 3, 1>& t);

            HomogeneousMatrix operator*(const HomogeneousMatrix& H) const;

            Eigen::Matrix<double, 3, 3> R;
            Eigen::Matrix<double, 3, 1> t;
    };

    class LinkTransform {
        public:
            static constexpr char REVOLUTE = 0;
            static constexpr char PRISMATIC = 1;
            static constexpr char FIXED = 2;

            LinkTransform(double theta, double d, double a, double alpha, char variable);

            void update(double joint_variable);
            void refresh_matrix();

            HomogeneousMatrix H;
            double theta, d, a, alpha;
            char variable, joint_type;

        private:
            double joint_variable_ = 0;
    };

    class KinematicChain {
        public:
            KinematicChain(std::size_t num_links) : num_links(num_links) {};

            void add_link(double theta, double d, double a, double alpha, char variable);
            HomogeneousMatrix get_matrix(std::size_t of, std::size_t wrt);
            
            void update_transforms(std::vector<double> joint_variables);

            Eigen::Matrix<double, 6, Eigen::Dynamic> get_jacobian();
            Eigen::VectorXd joint_velocities_for(Eigen::VectorXd twist);

            std::size_t num_links;
            std::vector<LinkTransform> link_transforms;      
    };
} // namespace kinematics


#endif