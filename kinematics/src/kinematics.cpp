#include "kinematics/kinematics.hpp"

namespace kinematics {
    HomogeneousMatrix::HomogeneousMatrix(const Eigen::Matrix<double, 3, 3>& rotation, const Eigen::Matrix<double, 3, 1>& translation) : 
        R(rotation),
        t(translation) {};

    HomogeneousMatrix HomogeneousMatrix::operator*(const HomogeneousMatrix& H) const {
        Eigen::Matrix<double, 3, 3> rotation = R * H.R;
        Eigen::Matrix<double, 3, 1> translation = R * H.t + t;

        return HomogeneousMatrix(rotation, translation);
    };
} // namespace kinematics