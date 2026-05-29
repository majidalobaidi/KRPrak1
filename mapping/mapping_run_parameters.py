"""
In this file the global parameters for the simulation are specified.
You can uncomment the respective blocks of code or define your
own start_pose and path variables.
"""

drive_path_velocity= 0.9 # specifies the velocity of the simulated robot 

map_resolution=0.05 # high - 0.05m ; low - 0.1m

# you can switch to a reference implementation by setting this to False
use_student_code = True

# start pose in the central room and coverage path for mapping the complete building
start_pose={"x":-0.5,"y":-.5,"theta":3.14}
path=[[-0.5,-0.5],[-1.8,-0.5],[-1.8,-2.3],[1.5,-2.5],[1.5,1.5],[-1.8,1.6],[-1.9,3.5],[-3.,3.5],[-3.,4.5],[0.,4.5],[0.0,3.5],[3.5,3.5],[3.5,-3.3],[-3.8,-3.3],[-3.8,-0.5],[-2.2,-0.5],[-2.2,1.4],[-2.5,1.5]] 

# path directly going to dynamic obstacles
# path=[[-0.5,-0.5],[-1.8,-0.5],[-2.2,1.5],[-2.5,1.5]] 
