from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
import os

"""
This is a ROS launch file, which describes the structure and parametrization of
a ROS application consisting of several ROS nodes.

You should implement the instanziation of the necessary nodes according to the 
comments below. The detector node is given as an example.

After the file has been completed you can run the application.
Because the application needs either a real robot or a simulation of a robot for
operation, there is a predefined launch file for the gazebo simulation which 
brings up the gazebo simulator and the includes this lauch file.

Thus for testing the application you can either use the ROS2 Complex ... Task 
in the visual studio code Task Manager, or you start 

ros2 launch ros_student ros_gz_node.launch.py

from a terminal.
"""

# Configuration parameters

# we set a goal outside the map area to make the robot explore all undiscovered
# open frontiers in the map. 
goal = {'x': -5.0, 'y': 5.0, 'theta': 0.0} 

drive_velocity = 0.5

# define which implementation is used for the mapper
use_student_mapping_code = False # so we use the reference implementation

def generate_launch_description():
    # definition of parameters
    path_package_name='path_planning'
    map_package_name='mapping'
    mcl_package_name='mcl'
    use_sim_time = LaunchConfiguration('use_sim_time', default='True')
   
    #definition of the detector node responsible for finding the ball in the image
    detector_node = Node(
        package='ros_student',
        executable='detector_node',
        name='detector_node',
        parameters=[          
            {'use_sim_time': use_sim_time},
            ],
        output={'both': 'log'})

    # ROS student node
    # Add your own node as a central definition of the robots behavior.
    # This node consumes the object detections and sends goal poses for the 
    # navigation.
    ros_student_node = Node(
        package = 'ros_student',
        # add the executable variable with the value 'ros_student_node'

        # add the name variable with the value 'ros_student_node'

        # add the parameters to the node 'use_sim_time' in order to use the simulation time

        # add the output variable with the value 'screen' in  order to get the output in the terminal
    
    )

    # mapping node
    # This node uses the laser scan to build an occupancy map, which is used to 
    # realize the exploration behavior.
    mapping_node = Node(
        package = map_package_name,
        # add the executable variable with the value 'mapping_node'

        # add parameters to the node 'use_sim_time' in order to use the simulation time and
        # 'use_student_code':use_student_mapping_code in order to 
        # define if the student mapping code should be used or the reference implementation.
    
        # add the output variable with the value 'log' in  order 
        # to not get the output in the terminal

    )
    
    # drive path node
    # This node moves the robot to follow a planned path.
    drive_path = Node(
        package = path_package_name,
        # add the executable variable with the value 'drive_path'
        
        # add parameters to the node 'use_sim_time' in order to use the simulation time and
        # 'drive_velocity' in order to set the drive path velocity
        
        # add the output variable with the value 'log' in  order 
        # to not get the output in the terminal

    )

    # path_planning node
    # This node plans a path in the latest map and provides it for the drive_path node.
    # We set the goal pose outside the maze, such that the robot explores the 
    # whole map while planning through undiscovered map areas.
    path_planning= Node(
        package=path_package_name,
        # add the executable variable with the value 'path_planning'
        
        # add parameters to the node 'use_sim_time' in order to use the simulation time, 
        # 'goal_posex' in order to set the goal position x,
        # 'goal_posey' in order to set the goal position y and 
        # 'goal_poser' in order to set the goal position theta; this will be the robot's initial goal pose

        # add the output variable with the value 'log' in  order 
        # to not get the output in the terminal
    )

    # the returned launch description contains the individual nodes' descriptions
    return LaunchDescription([
        detector_node,
        mapping_node,
        path_planning,
        drive_path,
        ros_student_node
    ])