"""
In this file the global parameters for the simulation are specified.
You can uncomment the respective blocks of code or define your
own start_pose and other variables.
"""
occupancy_threshold = 0.4 # probability value in the occupnacy map considered to be an obstacle
static_path = True # True if the path is static and should not be replanned in regular intervalls
robot_dilation = 0.3 # specifies the dilation area around obstacles
use_student_planning_code = True # True if the student code will be used, reference implmentation otherwise

planner = 'astar' # astar or dijkstra
visualize = False # True if the planning algorithms should be visualized


"""
The following block of definitions is for the planning experiment on a static map.
You can select one of the predefined sets of parameters.
"""

drive_path_velocity = 0.6 # specifies the velocity of the simulated robot
start_pose = {"x":-2.5,"y":0.0,"theta":-1.57}
goal_pose = {"x":4.0,"y":-4.0,"theta":1.57}

# drive_path_velocity = 0.7 # specifies the velocity of the simulated robot
# start_pose = {"x":-3.0,"y":-4.5,"theta":1.57}
# goal_pose = {"x":4.0,"y":4.0,"theta":1.57}

# drive_path_velocity = 0.8 # specifies the velocity of the simulated robot
# start_pose = {"x":4.0,"y":-4.0,"theta":1.57}
# goal_pose = {"x":-4.5,"y":4.5,"theta":1.57}

"""
Parameters for the path planning and mapping experiment. 
Comment above parameters and uncomment below parameters to use them.
"""

# drive_path_velocity = 1. # specifies the velocity of the simulated robot
# map_resolution = 0.1 # high - 0.05m ; low = 0.1m
# planner = 'astar' # astar or dijkstra
# occupancy_threshold = 0.7 # probability value in the occupnacy map considered to be an obstacle
# static_path = False # True if the path is static and should not be replanned in regular intervalls
# robot_dilation = 0.2 # specifies the dilation area around obstacles
# use_student_planning_code = True # True if the student code will be used, reference implmentation otherwise
# use_student_mapping_code = False # True if the student code will be used, reference implmentation otherwise

# start_pose = {"x":0.0,"y":0.0,"theta":-1.57}
# goal_pose = {"x":-4.0,"y":4.0,"theta":1.57}