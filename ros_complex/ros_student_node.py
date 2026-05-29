import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Pose
from vision_msgs.msg import BoundingBox2D, BoundingBox2DArray,Pose2D
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import TransformListener, Buffer
from tf2_geometry_msgs import do_transform_pose_stamped

"""
    In this file, you will implement a ROS2 node that subscribes to the detection 
    bounding boxes, depth image and the camera info topics, reacts on
    detections of the orange ball, and calculates the goal pose for the robot 
    to move towards the the detected object. 
    This goal pose is to be published to the /goal_pose topic.
    
    Consumed data are as follows:
    The /camera_info topic provides the intrinsic parameters of the camera. 
    These will be used to calculate the 3D position of the detected object.
    The node will also use the cv_bridge library to convert the /depth_image
    from ROS2 message format to OpenCV format.
    The BoundingBox2DArray, published by the detector, give the bounding boxes 
    of the detected objects in the color image. 
    These will be used to calculate the center of the detected object.
    After that, the depth value at the center of the bounding box and the camera 
    intrinsics will be used to calculate the 3D position of the detected object.
    Since there can be multiple detections of the searched object,
    the node will keep a list of them and calculate their mean pose.
    The tf2 library will be used to transform the pose from the camera 
    coordinates to the odom frame, which is the map coordinates for the path 
    planner.
    At last the mean pose will be published to the /goal_pose topic, which 
    triggers the planner to generate a new path towards the goal (object).
"""

class RosStudent(Node):
    # Subscriptions: 
    #    /bounding_boxes BoundingBox2DArray detection bounding boxes in image,
    #    /depth_camera_image Image depth image
    #    /robot_camera_info CameraInfo camera intrinsics
    # Publishes: /goal_pose PoseStamped end pose
    def __init__(self):
        super().__init__('ros_student_node')

         # Subscriptions to the bounding boxes, depth image and camera info topics. 
        # The topics are named as follows:
        # '/bounding_boxes' for the BoundingBoxes, 
        # '/depth_camera_image' for the depth image and 
        # '/robot_camera_info' for the CameraInfo.
        # The subscriptions are created with a queue size of 10.
        # Don't forget to set a callback function for each subscription.

        self.detection_subscription = self.create_subscription(BoundingBox2DArray, '/bounding_boxes', self.detection_callback, 10)

        """replace the strings with the correct subsciptions and publications"""
        self.depth_subscription = # ... '/depth_camera_image'
        self.cam_info_subscription = # ... '/robot_camera_info'

        # Publisher to the /goal_pose topic. The topic is of type PoseStamped
        # and has a queue size of 10.
        self.publisher = # ... 'goal_pose'


        # Initialize camera intrinsic parameters these should be replaced by the
        # concrete values later in the camera info topic callback 
        self.fx = 0.0
        self.fy = 0.0
        self.cx = 0.0
        self.cy = 0.0

        # Initialize the cv_bridge to convert ROS2 image messages to OpenCV format
        self.bridge = CvBridge()

        # Initialize the goal pose and the list of poses and the depth image variables
        self.goal_pose = None
        self.pose_list = []
        self.depth_img = None

        # Initialize the tf2 buffer and listener
        # The tf2 buffer is used to store the transforms between the camera and the odometry frames.
        # The tf2 listener is used to listen to the transforms and store them in the buffer.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    """ Implement the callback function for the camera info topic. 
        This function should extract the intrinsic parameters from the 
        CameraInfo message and store them in the class variables.
        The intrinsic parameters are the focal length in pixels (fx, fy) 
        and the principal point (cx, cy).
        The focal length is the distance between the camera center and the 
        image sensor in pixels.   
        The principal point is the point where the optical axis intersects 
        the image plane.
        The principal point is usually at the center of the image.
        The intrinsic parameters are safed in the 3x3 camera matrix K, 
        accessed as msg.k[0], msg.k[4], msg.k[2] and msg.k[5]. """
    
    def cam_info_callback(self, msg: CameraInfo):
        # Extract camera intrinsic parameters from the message
        # Focal length in pixels (x-axis)
        # Focal length in pixels (y-axis)
        # Principal point x-coordinate
        # Principal point y-coordinate
        return
    
    """ Implement the callback function for the depth image topic.
        This function should convert the depth image from ROS2 message format 
        to OpenCV format using the cv_bridge library (self.bridge).
        The function 'imgmsg_to_cv2', provided by the bridge, 
        takes an image message and color code ('32FC1' in this case) 
        and converts it to a numpy array by the size of the image WxH.
        The transformed depth image should be stored in the class variable 
        self.depth_img. """
    def depth_callback(self, msg: Image):
        return
    
    """ Implement the callback function for the detection bounding boxes topic.
     This function should check if there are one or more detected objects in the list.
     If it is, it should call the calculate_goal_pose function with the detected 
     bounding box and the depth image. The detector is trained on a ball as the target.
     If the list of detection is empty, the function should return without doing anything."""
    def detection_callback(self, msg: BoundingBox2DArray):
        if not msg.boxes or len(msg.boxes) == 0 :
            return  # No detections
        # otherwise call the self.calculate_goal_pose method with the box and the self.depth_img

    """ Implement the function transform_to_map.
        This function should transform the pose from the camera image frame 
        ('camera_optical_link') to the odometry frame ('odom') using the tf2 library.
        Therefore at first the transform between the camera image frame and the odometry frame 
        is looked up using the tf2 buffer by means of the 'lookup_transform' function.
        It takes the target frame ('odom'), source frame ('camera_link_optical'), 
        and the time stamp (rclpy.time.Time() or self.get_clock().now().to_msg()).
        The transform is then applied to the input pose by means of the 
        'do_transform_pose_stamped' function from the tf2_geometry_msgs library."""
    def transform_to_map(self, pose: PoseStamped) -> PoseStamped:
        # Transform the pose to the map frame and return it
        return transformed_pose

    """ Implement the function get_mean_pose.
        This function should calculate the mean pose of the detected objects in
        the given list of poses.
        The mean pose is calculated by averaging the x and y coordinates 
        (since the map and odom is in 2D) of the poses in the list.
        The mean pose is then returned as a PoseStamped message. 
        PoseStamped message has a header with a time stamp and frame_id ('odom') 
        and a member pose with position and orientation (in quaternions).
        All pose components are listed on the ros2 documentation page.
        The mean pose should be returned to be published to the /goal_pose topic."""
    def get_mean_pose(self, poses: list[PoseStamped]) -> PoseStamped:
        if not poses:
            return None

        mean_pose = PoseStamped()
        mean_pose.header.stamp = self.get_clock().now().to_msg()
        mean_pose.header.frame_id = 'odom'
        # mean_pose.pose.position.x = ....
        return mean_pose
    
    """ Implement the function calculate_goal_pose. 
        This function is the main function of this node.
        It should calculate the world position of the detected object using 
        the depth image, bounding box and the camera intrinsic parameters.
        You should make use of the functions defined above.
    """
    def calculate_goal_pose(self, bbox: BoundingBox2D, depth_img: Image):
        # Compute object position assuming it's on the ground
        if depth_img is None:
            return
        
        # Calculate the center pixel of the bounding box

        # center_pixel_x = 
        # center_pixel_y = 

        # Get the depth value at the center pixel of the bounding box by 
        # accessing the depth image
        # The depth image is a 2D array of depth values in meters and 
        # has to be indexed with [y,x]

        # depth_value = 

        # Project to 3D world coordinates using the camera intrinsic parameters
        # The depth value is the distance from the camera to the object in meters

        # object_in_camera_x =
        # object_in_camera_y =
        # object_in_camera_z =

        # Calculate a pose in the camera image frame and build a PoseStamped 
        # The pose is a 3D point in the camera image frame
        # The orientation is set to (0, 0, 0, 1) which means no rotation
        object_pose = PoseStamped()
        object_pose.header.stamp = self.get_clock().now().to_msg()
        object_pose.header.frame_id = 'camera_link_optical'
        object_pose.pose.position.x = object_in_camera_x
        object_pose.pose.position.y = object_in_camera_y
        object_pose.pose.position.z = object_in_camera_z
        object_pose.pose.orientation.x = 0.0
        object_pose.pose.orientation.y = 0.0
        object_pose.pose.orientation.z = 0.0
        object_pose.pose.orientation.w = 1.0

        # Transform the pose to the odometry frame using the transform_to_map function
        self.goal_pose = self.transform_to_map(object_pose)
        # you should set the z position to 0 (on the ground) 
        self.goal_pose.pose.position.z = 0.0

        # Append the goal pose to the list of poses
        # and limit the length of the list to 10 poses
        self.pose_list.append(self.goal_pose)
        if len(self.pose_list) > 10:
            self.pose_list.pop(0)

        # Calculate the mean pose of the detected object using the get_mean_pose function 
        # and publish it to the /goal_pose topic

        # For the goal pose in odometry frame only x and y are relevant. 
        # Orientation and z are set to 0.0, 0.0, 0.0, 1.0 and 0.0 respectively.
        # averaged_goal_pose =

        self.publisher.publish(averaged_goal_pose)
        return

def main(args=None):
    rclpy.init(args=args)

    ros_student = RosStudent()

    rclpy.spin(ros_student)
    ros_student.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
