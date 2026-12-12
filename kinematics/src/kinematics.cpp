#include "kinematics/kinematics.hpp"
#include <cmath>
#include <cstddef>
#include <vector>

namespace kinematics {
    HomogeneousMatrix::HomogeneousMatrix(const Eigen::Matrix<double, 3, 3>& R, const Eigen::Matrix<double, 3, 1>& t) : 
        R(R),
        t(t) {};

    HomogeneousMatrix HomogeneousMatrix::operator*(const HomogeneousMatrix& H) const {
        Eigen::Matrix<double, 3, 3> rotation = R * H.R;
        Eigen::Matrix<double, 3, 1> translation = R * H.t + t;

        return HomogeneousMatrix(rotation, translation);
    };

    LinkTransform::LinkTransform(double theta, double d, double a, double alpha, char joint_type) :
        theta(theta),
        d(d),
        a(a),
        alpha(alpha),
        joint_type(joint_type) {
            double cT = std::cos(theta);
            double sT = std::sin(theta);

            double cA = std::cos(alpha);
            double sA = std::sin(alpha);

            Eigen::Matrix<double, 3, 3> R;
            R <<    cT,    -sT * cA,    sT * sA,
                    sT,     cT * cA,   -cT * sA,
                    0,          sA,         cA;
            
            Eigen::Matrix<double, 3, 1> t;
            t <<    a * cT,
                    a * sT,
                    d;
                
            H.R = R;
            H.t = t;

            H_.R = R;
            H_.t = t;
    }

    void LinkTransform::update(double joint_variable) {
        if (joint_type == LinkTransform::FIXED) {
            return;
        } else if (joint_type == LinkTransform::REVOLUTE) {
            double cT = std::cos(joint_variable);
            double sT = std::sin(joint_variable);

            Eigen::Matrix<double, 3, 3> rot;
            rot <<  cT,     -sT,    0,
                    sT,      cT,    0,
                    0,        0,    1;
            
            H.R = H_.R * rot;
        } else if (joint_type == LinkTransform::PRISMATIC) {
            Eigen::Vector3d trans;
            trans << 0, 0, joint_variable;
            
            H.t = H_.R * trans + H_.t;
        }
    }

    void KinematicChain::add_link(double theta, double d, double a, double alpha, char joint_type) {
        if (link_transforms.size() < num_links) {
            link_transforms.emplace_back(theta, d, a, alpha, joint_type);
        }
    }

    HomogeneousMatrix KinematicChain::get_matrix(std::size_t of, std::size_t wrt) {
        if (of > link_transforms.size()) {
            // error
        }

        if (of == wrt) {
            return HomogeneousMatrix{};
        }

        HomogeneousMatrix H = link_transforms[wrt].H;
        for (std::size_t i = wrt + 1; i < of; i++) {
            H = H * link_transforms[i].H;
        }

        return H;
    }

    void KinematicChain::update_transforms(std::vector<double> joint_variables) {
        if (joint_variables.size() > link_transforms.size()) {
            return;
        }

        for (std::size_t i = 0; i < joint_variables.size(); i++) {
            link_transforms[i].update(joint_variables[i]);
        }
    }

    Eigen::Matrix<double, 6, Eigen::Dynamic> KinematicChain::get_jacobian() {
        int cols = link_transforms.size();
        Eigen::Matrix<double, 6, Eigen::Dynamic> J(6, cols);
        J.setZero();
        
        HomogeneousMatrix EE_wrt_0 = get_matrix(link_transforms.size(), 0);

        for (std::size_t joint = 0; joint < link_transforms.size(); joint++) {
            char joint_type = link_transforms[joint].joint_type;

            HomogeneousMatrix joint_wrt_0 = get_matrix(joint + 1, 0);
            Eigen::Vector3d joint_z_wrt_0 = joint_wrt_0.R.block<3, 1>(0, 2);

            if (joint_type == LinkTransform::REVOLUTE) {
                Eigen::Vector3d v = joint_z_wrt_0.cross(
                    EE_wrt_0.t - joint_wrt_0.t
                );

                J.block<3, 1>(0, joint) = v;
                J.block<3, 1>(3, joint) = joint_z_wrt_0;
            } else if (joint_type == LinkTransform::PRISMATIC) {
                J.block<3, 1>(0, joint) = joint_z_wrt_0;
                J.block<3, 1>(3, joint).setZero();
            } else {
                break;
            }
        }

        return J;
    }

    Eigen::VectorXd KinematicChain::joint_velocities_for(Eigen::VectorXd twist) {
        Eigen::Matrix<double, 6, Eigen::Dynamic> J = get_jacobian();
        return J.colPivHouseholderQr().solve(twist);
    }
} // namespace kinematics