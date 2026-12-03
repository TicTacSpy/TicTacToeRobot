import cv2
import numpy as np


class ComputerVision:
    def __init__(self, robot):
        self.robot = robot

    # *******************************************************************
    # ********************** Computer Vision ****************************
    # *******************************************************************
    def findDesiredPosition(self, lower, upper, current_image_bgr, tt, current_q):
        mask = cv2.inRange(current_image_bgr, lower, upper)
        #res = cv2.bitwise_and(src1=current_image_bgr, src2=current_image_bgr, mask=mask)
        
        # imshow is already called on the actual image in ur53_controller.py
        # just view the mask here
        #cv2.imshow('mask',mask)
        #cv2.imshow('res',res)
        
        # location of the block
        contours, hierarchy = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # nothing visible inside the mask (block not yet visible)
        if not contours:
            return None
        
        # find the largest contour
        largest_contour = contours[0]
        largest_contour_area = cv2.contourArea(contours[0])
        
        for c in contours[1:]:
            area = cv2.contourArea(c)
            
            if area > largest_contour_area:
                largest_contour = c
                largest_contour_area = area
        
        # get a dictionary of image moments
        # (weighted averages of pixel intensities describing
        # area, center of mass, orientation)
        # M["m00"]: number of pixels / area; equal to cv2.contourArea()
        # M["m10"]: sum of all x-coordinates inside the shape
        # M["m01"]: sum of all y-coordinates inside the shape
        M = cv2.moments(largest_contour)
        
        if M["m00"] == 0:
            return None
            
        cx = M["m10"] / M["m00"] # average x-coordinate
        cy = M["m01"] / M["m00"] # average y-coordinate
        
        # compute pixel error from image center
        # using width, height, average x-coordinate, average y-coordinate
        # note that (w / 2), (h / 2) is the center, aka where the camera is at
        w, h = current_image_bgr.shape[1], current_image_bgr.shape[0]
        
        # 2D pixel errors measuring how far off-center the detected
        # object is inside the frame
        err_u = cx - (w / 2) # + if block to the right; - if to the left
        err_v = cy - (h / 2) # + if block is below; - if above
        
        # convert required change from pixels to meters
        k_p = 0.0002
        du_cam = - k_p * err_u
        dv_cam = - k_p * err_v
                
        curr_pos = self.robot.position
        target_x = curr_pos[0] + dv_cam
        target_y = curr_pos[1] + du_cam
        target_z = curr_pos[2]
        
        # determine whether we are ready to lower the end-effector
        dist = np.hypot(du_cam, dv_cam)
        
        # keep it above for good visibility and no block smacking
        # lower the end-effector down once ready
        if dist < 0.01:
            if target_z > self.robot.gripper_close_height:
                # keep it above for good visibility and no block smacking
                target_z -= 0.005
            else:
                self.robot.lockin_pos = [target_x, target_y + self.robot.offset, target_z]
                # update current segment
                self.robot.setSegment(tt, current_q, None)
        
            
        return [target_x, target_y, target_z]