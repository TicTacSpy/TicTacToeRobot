class TrajectoryGeneration:
    def __init__(self, robot):
        self.robot = robot

    # *******************************************************************
    # ***************** Trajectory Generation ***************************
    # *******************************************************************
    def generateTrajectory(self, positions, tt):     
        
        # interpolation times needed
        times = []   
        for prev, next in zip(positions, positions[1:]):
            times.append(self.computeDuration(prev,next))
        
        # interpolate    
        i = 0
        timeSegmentCount = 0
        relativeTime = tt - self.robot.segment_start_tt
                
        while i < len(times):
            currTime = relativeTime - timeSegmentCount
        
            # find current position
            if currTime < times[i]:
                return self.interpolatePosition(
                    positions[i], positions[i+1],
                    currTime, times[i])
                    
            # recall previous time spent
            else:
                timeSegmentCount += times[i]
                i += 1
                
        else:
            return positions[i]
                    
        
    def computeDuration(self, prev, next):
        """
        Finds the slowest time needed across all angle changes
        to ensure that every angle moves at most 0.5 rad/s
        """
        
        # exclude the True/False gripper setting from the computation
        longest_time = max(
            self.timeBetweenAngles(p, n)
            for p, n in zip(prev[:-1], next[:-1])
        )
    
        # ensure that a change that only updates the gripper does not return 0,
        # which would cause division by 0
        # no particular amount of time is needed in the simulation to open/close the gripper
        # so the choice is arbitrary
        return max(longest_time, 10)
        
            
    def timeBetweenAngles(self, prev, next):
        """
        Finds the slowest time needed across 1 angle change
        to ensure the angle moves at most 0.5 rad/s
        """
        
        # diff is the difference between the two angles
        diff = abs(next - prev)
        
        # Find the time that stays under the limit
        # velocity = ((6t / T^2) - (6t^2 / T^3))(diff)
        # max_velocity is at t=T/2: (3/T - 3/2T)(diff) = (3/2T)(diff) <= 0.5
        # T = 3(diff)
        
        # constant
        constant = 3/(2 * self.robot.joint_limit)
        
        # timestep is provided
        timestep = 62.5
        
        return constant * diff * timestep
    
    def interpolatePosition(self, prev, next, currTime, totalTime):
        """
        Interpolate positions between each angle pair
        """
        angles = [
            self.interpolatePositionBetweenAngles(p,n,currTime,totalTime)
            for p,n in zip(prev[:-1], next[:-1])
        ]
        
        if currTime < totalTime / 2:
            angles.append(prev[-1])
        else:
            angles.append(next[-1])
            
        return angles
    
    
    def interpolatePositionBetweenAngles(self, prev, next, currTime, totalTime):
        """
        Interpolate position between a particular angle
        """
        # diff is the difference between the two angles
        diff = next - prev
        
        # position = theta_start + s(t)(diff)
        # s(t) = 3t^2/T^2 - 2t^3/T^3
        
        s = 3*(currTime/totalTime)**2 - 2*(currTime/totalTime)**3
        
        return prev + s*diff