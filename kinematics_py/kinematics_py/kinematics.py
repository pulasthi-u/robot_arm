import numpy as np

# so i shud do error handlng and such ig.
# Can i like modify things in place rather than create new instances?

class HomogeneousMatrix:

    def __init__(self, R, t):
        self.R = R
        self.t = t

    def __mul__(self, other):
        R = self.R @ other.R
        t = self.R @ other.t + self.t

        return HomogeneousMatrix(R, t)

class LinkTransform:
    REVOLUTE = 0
    PRISMATIC = 1
    FIXED = 2

    I = HomogeneousMatrix(np.eye(3), np.zeros((3, 1)))

    def __init__(self, theta, d, a, alpha, variable):
        self.theta = theta
        self.d = d
        self.a = a
        self.alpha = alpha

        self.variable = variable

        if (variable == 0 or variable == 3):
            self.joint_type = LinkTransform.REVOLUTE
        elif (variable == 1) or (variable == 2):
            self.joint_type = LinkTransform.PRISMATIC
        elif (variable == -1):
            self.joint_type = LinkTransform.FIXED

        self.refresh_matrix()

    def update(self, joint_variable):
        v = self.variable

        if v == -1:
            return

        if v == 0:
            self.theta = joint_variable
        elif v == 1:
            self.d = joint_variable
        elif v == 2:
            self.a = joint_variable
        elif v == 3:
            self.alpha = joint_variable

        self.refresh_matrix()

    def refresh_matrix(self):
        cT = np.cos(self.theta)
        sT = np.sin(self.theta)

        cA = np.cos(self.alpha)
        sA = np.sin(self.alpha)

        R = np.array([
            [cT,    -sT * cA,    sT * sA],
            [sT,     cT * cA,   -cT * sA],
            [ 0,          sA,         cA]
        ])

        t = np.array([
            [self.a * cT],
            [self.a * sT],
            [     self.d]
        ])

        self.R = R
        self.t = t
    
    def get_homogeneous_matrix(self):
        self.refresh_matrix()

        return HomogeneousMatrix(self.R, self.t)
        # return np.block([
        #     [          self.R,           self.t],
        #     [np.zeros((1, 3)),  np.ones((1, 1))]
        # ])

    @staticmethod
    def multiply(A, B):
        R = A.R @ B.R
        t = A.R @ B.t + A.t

        return R, t


class KinematicChain:

    def __init__(self):
        self.link_transforms = []

    def add_link(self, theta, d, a, alpha, variable):
        matrix = LinkTransform(theta, d, a, alpha, variable)
        self.link_transforms.append(matrix)

        # first matrix is the matrix of link 1 wrt link 0 (fixed base/world/earth?)

    def get_matrix(self, of, wrt):
        if of > len(self.link_transforms):
            # Error
            return

        if of == wrt:
            return LinkTransform.I

        H = self.link_transforms[wrt].get_homogeneous_matrix()
        for i in range(wrt + 1, of):
            H = H * self.link_transforms[i].get_homogeneous_matrix()

        return H

    def update_matrices(self, joint_variables):
        for i in range(len(self.link_transforms)):
            joint_variable = joint_variables[i]
            self.link_transforms[i].update(joint_variable)

    def get_ee_jacobian(self):
        J = []

        end_wrt_0 = self.get_matrix(len(self.link_transforms), 0)

        for joint in range(len(self.link_transforms)):
            joint_type = self.link_transforms[joint].joint_type

            joint_wrt_0 = self.get_matrix(joint, 0)
            joint_z_wrt_0 = joint_wrt_0.R[:, 2:3]

            if joint_type == LinkTransform.REVOLUTE:
                # Translational velocity
                v = np.linalg.cross(
                    joint_z_wrt_0,
                    end_wrt_0.t - joint_wrt_0.t,
                    axis=0
                )

                # Angular velocity
                w = joint_z_wrt_0
            elif joint_type == LinkTransform.PRISMATIC:
                # Translation velocity
                v = joint_z_wrt_0

                # Angular velocity
                w = np.zeros((3, 1))

            elif joint_type == LinkTransform.FIXED:
                break

            J.append(np.vstack([v, w]))

        return np.hstack(J)

    def joint_velocities_for(self, translational_velocity, angular_velocity):
        J = self.get_ee_jacobian()

        v = np.vstack([translational_velocity, angular_velocity])

        return np.linalg.solve(J, v)