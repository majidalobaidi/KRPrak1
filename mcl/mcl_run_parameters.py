"""
In this file the global parameters for the simulation are specified.
You can uncomment the respective blocks of code or define your
own start_pose and path variables.
"""

"""
Experiment 3.1 and 3.2: Robot is not driving, for initial particle visualization and distance transform.
Uncomment this block to activate.
"""
drive_path_velocity = 0.0  # specifies the velocity of the simulated robot
map_resolution = 'low'     # high = 0.01m ; low = 0.1m
start_pose = {'x': -0.5, 'y': -3.0, 'theta': 1.57}
path = [[-0.5, -3.0], [-0.5, -4.0]]  # a straight line

"""
Experiment 3.3: For sensor model visualization, grid initialization, and static pose.
Uncomment this block to activate.
"""
# drive_path_velocity = 0.0  # specifies the velocity of the simulated robot
# map_resolution = 'high'    # high = 0.01m ; low = 0.1m
# start_pose = {"x": -2.5, "y": -3.0, "theta": -0.75}
# path = [[-2.5, -3.0], [-2.5, -4.0]]

"""
Experiment 3.4: Robot moves slowly, for observing update steps and resampling.
Uncomment this block to activate.
"""
# drive_path_velocity = 0.05  # specifies the velocity of the simulated robot
# map_resolution = 'high'     # high = 0.01m ; low = 0.1m
# start_pose = {"x": -2.5, "y": -3.0, "theta": -0.75}
# path = [[-2.5, -3.0], [-2.3, -3.2], [-2.5, -3.0], [-2.3, -3.2], [-2.5, -3.0], [-2.3, -3.2], [-2.5, -3.0]]

"""
Experiments 3.5, 3.6, 3.7: Robot moves at normal speed, for full MCL and global localization.
Uncomment this block to activate.
"""
# drive_path_velocity = 0.5  # specifies the velocity of the simulated robot
# map_resolution = 'high'    # high = 0.01m ; low = 0.1m
# start_pose = {"x": -2.5, "y": -3.0, "theta": -0.75}
# path = [[-2.5, -3.0], [-2.3, -3.2], [-2.5, -3.0], [-2.3, -3.2], [-2.5, -3.0], [-2.3, -3.2], [-2.5, -3.0],
#         [-2.0, -3.0], [-1.5, -3.0], [-1.0, -3.0], [-0.5, -3.0], [0.0, -3.0], [0.5, -3.0], [1.0, -3.0],
#         [1.5, -3.0], [2.0, -3.0], [2.5, -3.0], [2.5, -2.5], [2.5, -2.0], [2.5, -1.5], [2.5, -1.0],
#         [2.5, -0.5], [2.5, 0.0], [2.5, 0.5], [2.5, 1.0], [2.5, 1.5], [2.5, 2.0], [2.5, 2.5], [2.5, 3.0]]

# start_pose={"x":-2.5,"y":0.0,"theta":-1.57}
# path=[[-2.5,0.0],[-2.5,-4.2],[-0.5,-4.2],[-0.5,0.6],[1.2,0.6],[1.2,-4.2],[3,-4.2],[3,0.6]] # zig zag in the southern room 

# start_pose={"x":-4.5,"y":4.5,"theta":-1.57}
# path=[[-4.5,4.5],[-4.5,2.5],[-3.5,2.5],[-3.5,2.],[0.,2.],[4.,4]] # navigating in the northern room with dynamic obstacles
