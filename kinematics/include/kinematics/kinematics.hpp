#ifndef KINEMATICS_HPP
#define KINEMATICS_HPP

#include <Eigen/Dense>

namespace kinematics {
    class HomogeneousMatrix {
        public:
            HomogeneousMatrix() : R(Eigen::Matrix<double, 3, 3>::Identity()), t(Eigen::Matrix<double, 3, 1>::Zero()) {};
            HomogeneousMatrix(const Eigen::Matrix<double, 3, 3>& rotation, const Eigen::Matrix<double, 3, 1>& translation);

            HomogeneousMatrix operator*(const HomogeneousMatrix& H) const;

            Eigen::Matrix<double, 3, 3> R;
            Eigen::Matrix<double, 3, 1> t;
    };
} // namespace kinematics


#endif