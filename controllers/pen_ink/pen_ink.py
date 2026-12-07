"""Controller of a physical pen (DEF PEN_A in the world, W8 grasp test).

The pen is its own small Robot because Webots only draws ink from a Pen
device of a robot. The ink stays on: a Pen only leaves ink on a surface
within its maxDistance (1 cm), so it draws only when the arm lowers it to
the board.
"""

from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())
robot.getDevice("pen").write(True)
print(f"[pen_ink] {robot.getName()}: ink on")

while robot.step(timestep) != -1:
    pass
