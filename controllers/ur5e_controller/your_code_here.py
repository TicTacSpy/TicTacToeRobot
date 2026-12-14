import numpy as np
from scipy.spatial.transform import Rotation as R

from controllers.ur5e_controller.robotics_functions.computer_vision import (
    ComputerVision,
)
from controllers.ur5e_controller.robotics_functions.inverse_kinematics import (
    InverseKinematics,
)
from controllers.ur5e_controller.robotics_functions.kinematic_helpers import *
from controllers.ur5e_controller.robotics_functions.trajectory_generation import (
    TrajectoryGeneration,
)


# This is the starter class you can modify with whatever methods/members you might need!
class RobotPlacerWithVision():
    def __init__(self):
        self.ik = InverseKinematics(self)
        self.traj_gen = TrajectoryGeneration(self)
        self.cv = ComputerVision(self)

        self.move_to_bird_eye_view = True
        self.red_in_box = False
        self.blue_in_box = False
        self.box_held = False
        
        # set self.t06
        self.ik.setTransformMatrix(self.getBirdEyeView())
        
        self.gripper_orientation = R.from_matrix(self.t06[:3, :3]).as_rotvec()
        
        self.joint_limit = 0.5
        
        # how far above the table the gripper should be when grabbing the block
        self.gripper_close_height = 0.170
        
        # camera is offset from the gripper
        self.offset = 0.055 # add to y when gripper is fixed at self.gripper_orientation
        self.lockin_pos = []
        
        # ensure time passes for gripper to close and open
        self.ready_time = 0 ## the tt value when lockin_pos is achieved
        self.gripper_time = 50 ## the time provided to change the gripper
        self.release_time = 0 ## the tt value when above the crate
        
        # raise up to prevent sideways dragging along the table, which
        # may wrench the block out of the robot's grasp
        self.raise_pos = []
        
        # ready to put in crate
        self.near_crate = False
        
        # know when each step changes to give information to generateTrajectory
        self.segment_start_tt = 0
        self.start_q = None
        self.goal_q = None
    
    @property
    def position(self):
        return self.t06[:3, 3]
    @property
    def orientation(self):
        return self.t06[:3, :3]
    
    @property
    def max_step(self):
        return self.joint_limit / 62.5  # 0.5 rad/s -> 0.008 rad/tick
        
    @property
    def task_complete(self):
        return self.red_in_box and self.blue_in_box
        
    def getRobotCommand(self, tt, current_q, current_image_bgr):
        """
        tt: timestep
        current_q: array of length 6 indicating angles of the joints but not including the gripper boolean
        current_image_bgr: current frame of the camera, represented in the BGR color space
        """

        # This is the code we will call. Please don't change the signature!

        # you should return a 7-length list with the desired joint angles and the gripper value
        # e.g., the following line would be for a random configuration with the gripper closed
        
        # [-0.343, -1.2, 1.5, -2.0, -1.57, 1.03, True]
        
        # Stay in place if nothing left to do
        if (self.task_complete):
            return [*current_q, False]
        
        # set current transformation
        self.ik.setTransformMatrix(current_q)
                
        # guide gripper over to block once gripper is next to block
        # handles how the gripper is guided to the block based on the
        # camera's center, not the gripper's
        if (self.lockin_pos):
            return self.moveToLockInPos(tt, current_q)
        
        # must take time to close the gripper    
        elif (self.ready_time):
            return self.closeGripper(tt, current_q)
        
        # raise block off the ground
        elif (self.raise_pos):
            return self.moveToRaisePos(tt, current_q)
        
        # must bring a block to the crate
        elif (self.box_held):
            # implementation removed since irrelevant to project
            # just returns the current position
            return [*current_q, self.box_held]
        
        elif (self.release_time):
            return self.openGripper(tt, current_q)
            
        elif (self.move_to_bird_eye_view):
            return self.moveToBirdEyeView(tt, current_q)
            
        # must find a block    
        else:
            return self.findBlock(tt, current_q, current_image_bgr)
    
    # *******************************************************************
    # ************************** Helpers ********************************
    # *******************************************************************
    def setSegment(self, tt, current_q, goal_q):
        self.segment_start_tt = tt
        self.start_q = np.array(current_q, dtype=float)
        self.goal_q = goal_q
    
    def isPositionEquivalent(self, pos1, pos2, tol=0.015):
        """Checks if arrays are roughly equivalent"""
    
        return np.linalg.norm(
                    np.round(pos1, 5) - np.round(pos2, 5)
               ) < tol

    def moveToLockInPos(self, tt, current_q):
        desired_pose = [*self.lockin_pos, *self.gripper_orientation]
        ik = self.ik.getIkTrajectory(tt, desired_pose, current_q)
            
        if (self.isPositionEquivalent(self.position, self.lockin_pos)):
            self.box_held = True
            self.lockin_pos = []
            self.ready_time = tt
            
            # update current segment
            self.setSegment(tt, current_q, None)
        
        return ik
    
    def closeGripper(self, tt, current_q):
        if (tt > self.ready_time + self.gripper_time):
            self.ready_time = 0
            self.raise_pos = [self.position[0], self.position[1], self.position[2] + 0.15]
            # update current segment
            self.setSegment(tt, current_q, None)
            
        return [*current_q, self.box_held]
        
    def moveToRaisePos(self, tt, current_q):
        desired_pose = [*self.raise_pos, *self.gripper_orientation]
        ik = self.ik.getIkTrajectory(tt, desired_pose, current_q)
            
        if (self.isPositionEquivalent(self.position, self.raise_pos)):
            self.raise_pos = []
            # update current segment
            self.setSegment(tt, current_q, None)
        
        return ik
        
    def openGripper(self, tt, current_q):
        if (tt > self.release_time + self.gripper_time):
            self.release_time = 0
            # update current segment
            self.setSegment(tt, current_q, None)
            # move to bird eye view
            self.move_to_bird_eye_view = True
            
        return [*current_q, self.box_held]

    def moveToBirdEyeView(self, tt, current_q):
        mtx = self.ik.getTransformMatrix(self.getBirdEyeView())
        desired_pose = [*mtx[:3,3], *self.gripper_orientation]
        ik = self.ik.getIkTrajectory(tt, desired_pose, current_q)
        
        if (self.isPositionEquivalent(self.position, desired_pose[:3])):
            self.move_to_bird_eye_view = False
            # update current segment
            self.setSegment(tt, current_q, None)
            
        return ik
        
    
    def findBlock(self, tt, current_q, img):
        if (img is None):
            return [*current_q, self.box_held]
    
        # thresholding method inspired by
        # https://www.geeksforgeeks.org/python/detection-specific-colorblue-using-opencv-python/
    
        if (not self.red_in_box):
            # mask for red
            lower = np.array([0,0,110])
            upper = np.array([10,10,255])
        
        elif (not self.blue_in_box):
            # mask for blue
            lower = np.array([110,0,0])
            upper = np.array([255,10,10])
        
            
        desired_position = self.cv.findDesiredPosition(lower, upper, img, tt, current_q)
        
        # find desired position based on visible block
        if desired_position:
            desired_pose = [*desired_position, *self.gripper_orientation]
            
        # if no block is yet visible, get a bird's eye view
        else:
            return self.moveToBirdEyeView(tt, current_q)
        
        # use IK and trajectory generation to get there
        ik = self.ik.servoStep(desired_pose, current_q)
        
        # [-0.343, -1.2, 1.5, -2.0, -1.57, 1.03, True]
        return ik

    # *******************************************************************
    # ************************ Test Positions ***************************
    # *******************************************************************
    def getBirdEyeView(self):
        """ Help the robot find a block if not currently visible"""
        return [-0.1, -1.6, 1.6, -1.7, -1.6, 0, False]
    