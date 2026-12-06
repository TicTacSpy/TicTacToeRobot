import numpy as np
from controllers.ur5e_controller.robotics_functions.kinematic_helpers import *
from scipy.spatial.transform import Rotation as R


class InverseKinematics:
    def __init__(self, robot):
        self.robot = robot

    # *******************************************************************
    # ******************** Forward Kinematics ***************************
    # *******************************************************************

    def setTransformMatrix(self, current_q):
        self.robot.t01 = T01(current_q[0])
        self.robot.t12 = T12(current_q[1])
        self.robot.t23 = T23(current_q[2])
        self.robot.t34 = T34(current_q[3])
        self.robot.t45 = T45(current_q[4])
        self.robot.t56 = T56(current_q[5])
        
        # matrix multiplication to get FK for each joint
        self.robot.t02 = self.robot.t01 @ self.robot.t12
        self.robot.t03 = self.robot.t02 @ self.robot.t23
        self.robot.t04 = self.robot.t03 @ self.robot.t34
        self.robot.t05 = self.robot.t04 @ self.robot.t45
        self.robot.t06 = self.robot.t05 @ self.robot.t56
        
    def getTransformMatrix(self, current_q):
        t01 = T01(current_q[0])
        t12 = T12(current_q[1])
        t23 = T23(current_q[2])
        t34 = T34(current_q[3])
        t45 = T45(current_q[4])
        t56 = T56(current_q[5])
        
        # matrix multiplication to get FK for each joint
        t02 = t01 @ t12
        t03 = t02 @ t23
        t04 = t03 @ t34
        t05 = t04 @ t45
        t06 = t05 @ t56
        
        return t06

    # *******************************************************************
    # ******************** Inverse Kinematics ***************************
    # *******************************************************************
    def servoStep(self, desired_pose, current_q):
        """
        Handles inverse kinematics and trajectory generation for movements with a constantly moving end-goal.
        e.g. for findBlock()
        """
        dq, _ = self.getInverseKinematicsDelta(desired_pose, current_q)

        peak = np.max(np.abs(dq))
        if peak > self.robot.max_step:
            dq *= self.robot.max_step / peak

        return [*(np.array(current_q) + dq), self.robot.box_held]

    def getIkTrajectory(self, tt, desired_pose, current_q):
        """
        Handles inverse kinematics and trajectory generation for movements with a fixed end-goal.
        e.g. moving to the crate
        """
                
        if (self.robot.start_q is None):
            self.robot.start_q = np.array(current_q, dtype=float)
        if (self.robot.goal_q is None):
            q = self.getInverseKinematics(desired_pose, current_q)
            self.robot.goal_q = np.array(q, dtype = float)
        
        current = np.append(self.robot.start_q, self.robot.box_held)
        next = np.append(self.robot.goal_q, self.robot.box_held)
        
        return self.robot.traj_gen.generateTrajectory(positions = [current, next], tt = tt)
    
    def getInverseKinematics(self, desired_pose, current_q,
        max_iters=100, tol=1e-4, max_step = 0.2
    ):
        # tt: current simulation timestep
        # desired_pose: a list of six for the desired position (3) and desired exponential coordinates (3)
        # current q is the list of six joint angles: initially the current six joint angles, and then the last commanded joint angles after that
        # a timestep is 0.016s (62.5 Hz)
        
        q = np.array(current_q, dtype=float) 

        for _ in range(max_iters):
            # current joint angles and error
            dq, err = self.getInverseKinematicsDelta(desired_pose, q)

            # close enough, can end
            if np.linalg.norm(err) < tol:
                break

            n = np.linalg.norm(dq)

            # only add as much as is allowed
            if (n > max_step):
                dq *= max_step / n

            # next position to go to
            q = q + dq

        self.setTransformMatrix(current_q) # restore
        
        return q

    def getJacobian(self):
        # 4x4 Identity matrix
        t00 = np.eye(4)

        # Jacobian: [J_v J_w]^T
        # columns of the Jacobian
        cols = [self.getVelocityComponent(True, T, self.robot.t06)
                for T in (t00, self.robot.t01, self.robot.t02, self.robot.t03, self.robot.t04, self.robot.t05)]

        # Put columns into matrix
        return np.column_stack(cols)

    def getInverseKinematicsDelta(self, desired_pose, current_q):
        self.setTransformMatrix(current_q)

        J = self.getJacobian()
        J_pinv = np.linalg.pinv(J)
                
        # error
        error = self.getError(desired_pose, self.robot.t06)
        
        # next
        return J_pinv @ error, error

    def getVelocityComponent(self, is_revolute, t0_i_minus_1, t0_end):
        # ******* extract z ********
        # the first 3 x 3 matrix within t is the rotation matrix
        # first 3 elements of 3rd column is the z of i relative to the base frame
        z = t0_i_minus_1[:3,2]
        linear = None
        angular = None
    
        if not is_revolute:
            # z for linear, 0 for angular
            linear = z
            angular = np.zeros(3)
            
        else:
            # return z x (pos of end - pos of joint i) for linear, z for angular
            
            # ******* extract pos_of_i *****
            pos_of_i = t0_i_minus_1[:3,3] # the first 3 elements of the 4th column yields position
            
            # ******* extract post_of_end ****
            pos_of_end = t0_end[:3,3] # the first 3 elements of the 4th column yields position
            
            cross = np.cross(z, pos_of_end - pos_of_i)
            
            linear = cross
            angular = z
            
        return np.hstack((linear, angular))
    
    def getError(self, goal, curr):
        """
        goal: a list of six for the desired position (3) and desired exponential coordinates (3)
        curr: t06
        """
        goal_pos = goal[:3]
        goal_rot = R.from_rotvec(goal[3:]).as_matrix()
        
        curr_pos = curr[:3,3]
        curr_rot = curr[:3,:3]
    
        # error
        error_position= goal_pos - curr_pos
        error_rotation= R.from_matrix(goal_rot @ curr_rot.T).as_rotvec()
        
        return np.hstack((error_position, error_rotation))