import math
import numpy as np
import cv2
import random
import copy
from geometry_msgs.msg import Pose2D
from sensor_msgs.msg import LaserScan


"""
First task is to implement a class for a particle representing a 2D pose.
That means it has to have a x,y coordinate member as well as a orientation theta.
In addition it is useful to implement a weight member variable, which is
required for the sensor update and the resampling step.
"""

class Particle2D:
    def __init__(self, x=0.0, y=0.0, theta=0.0, weight=1.):
        self.x = x
        self.y = y
        self.theta = theta
        self.weight = weight


"""
Define a procedure to distribute an intitial particle set in the area of the map.
This function should return a list of instances of your particle class.
The x,y coordinates should be in a range of [-5,5] to be inside the map.

You should choose the number of particles with care, since computation can
become quite expensive if particle count is high.
A good start point is 200 to 250 particles.

You can either randomize the particle position in the whole map range and full 2 pi 
orientation range for the global localization experiment.
Alternatively, you can intitialize the particles in a gaussian around the 
ground truth starting position of the robot for the tracking experiment.

For visualizing the weight distribution of the sensor model you can 
rasterize the local environment of the robots starting pose while keeping the
orientation fixed (e.g. similar to the robot's ground truth orientation).
"""
def init_belief(global_init=False, grid=False, grid_center=(-3.0, -3.5), grid_theta=-0.75, num_particles=200):
    particles = []
    if grid:
        size = int(np.sqrt(num_particles))
        for i in range(size):
            for j in range(size):
                x = grid_center[0] + (2.0/size)*i
                y = grid_center[1] + (2.0/size)*j
                theta = grid_theta
                particles.append(Particle2D(x, y, theta, 1.0))
    elif global_init:
        for _ in range(num_particles):
            x = random.uniform(-5, 5)
            y = random.uniform(-5, 5)
            theta = random.uniform(-math.pi, math.pi)
            particles.append(Particle2D(x, y, theta, 1.0))
    else:
        for _ in range(num_particles):
            x = random.gauss(0, 0.5)
            y = random.gauss(0, 0.5)
            theta = random.gauss(0, 0.2)
            particles.append(Particle2D(x, y, theta, 1.0))
    return particles


"""
In order to define a sensor model later on, we need to compute a map, which 
contains the distance in meters to the next wall in each cell.
This can be achieved by an edge detection followed by a distance transformation
using the opencv method dist = cv2.distanceTransform(input,cv2.DIST_L2,3,dstType = cv2.CV_32F)

parameter
---------
    map: a 2d numpy array containing the occupancy map data
    map_info: a struct of type nav_msgs/MapMetaData which has a member resolution (in m/cell)

return
------
    You should return a 2d np.array of the same shape as the input map containing the distances
    to the closest occupied map cells.
"""
def distance_transform_map(map, map_info):
    # Edge detection (Canny or difference method)
    # Convert map to uint8 if not already
    map_bin = np.array(map, dtype=np.uint8)
    # Find edges (walls)
    edges = cv2.Canny(map_bin, 50, 150)
    # Distance transform
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    dist_map = dist * map_info.resolution
    return dist_map

"""
Once we have a map containing the distances to the obstacles, we can compute the positions of
the scan rays endpoints and lookup the deviation. For an exact match we should get distance 0
and for slightly offset particle position the distance values in the map should increase.

The method gets the current particle set, the current range scan and the original occupancy 
map as well as the distance map you created in the method before.
The map_info structure provides the resolution (meters/cell) of the maps as well as 
the origin.x and origin.y which is the position of the map cell [0,0] in the world (in meter)

Iterate all particles and compute a weight for them.

parameter
---------
    particles: the list of particles of your particle type
    scan:   the lidar scan of type sensor_msgs/LaserScan (contains the ranges as a list 
            as well as the angle_min and angle_increment usefull to compute the direction of
            the i-th ray)
    map:    original occupancy grid as 2d np.array
    map_info: a struct of type nav_msgs/MapMetaData which has a member resolution (in m/cell).
    dist_map: your own distance map computed in the method before.
"""
def get_map_value(dist_map, map_info, map_x, map_y, resolution):
    h, w = dist_map.shape
    ix = int(round(map_x))
    iy = int(round(map_y))
    if ix < 0 or ix >= w or iy < 0 or iy >= h:
        # Out of bounds: return a large value
        return 5.0
    return dist_map[iy, ix]

def weight_update(particles, scan, map, map_info, dist_map, sigma=0.2, ray_step=5):
    for p in particles:
        # Check if particle is inside map bounds
        if p.x < -5 or p.x > 5 or p.y < -5 or p.y > 5:
            p.weight = 0.0
            continue
        p.weight = 0.0
        for ray in range(0, len(scan.ranges), ray_step):
            rng = scan.ranges[ray]
            if math.isinf(rng) or rng < 0.1:
                continue
            angle = scan.angle_min + scan.angle_increment * ray + p.theta
            endpoint_x = math.cos(angle) * rng + p.x
            endpoint_y = math.sin(angle) * rng + p.y
            map_x = (endpoint_x - map_info.origin.position.x) / map_info.resolution
            map_y = (endpoint_y - map_info.origin.position.y) / map_info.resolution
            dist = get_map_value(dist_map, map_info, map_x, map_y, map_info.resolution)
            # Gaussian weight
            p.weight += math.exp(-(dist ** 2) / (sigma ** 2))
        # Add a small constant to avoid zero weights
        p.weight += 0.1


"""
Once we have weighted particles, we want to implement the resampling method.
Select particles according to the their weight and clone them in a new list of particles.
You should make sure that the resulting particle set has the same length as the input.

parameter
---------
    particles: the weighted particle set of your own type

return
------
    a new list of particles of your type
"""
def resampling(particles, grounded_fraction=0.2):
    N = len(particles)
    weights = np.array([p.weight for p in particles])
    sum_w = np.sum(weights)
    if sum_w == 0:
        # All weights zero, reinitialize globally
        return init_belief(global_init=True, num_particles=N)
    weights = weights / sum_w
    new_particles = []
    # Stochastic Universal Sampling (SUS)
    n_grounded = int(N * grounded_fraction)
    n_sampled = N - n_grounded
    # SUS for sampled particles
    step = 1.0 / n_sampled
    start = random.uniform(0, step)
    positions = [start + i * step for i in range(n_sampled)]
    cumsum = np.cumsum(weights)
    idx = 0
    for pos in positions:
        while pos > cumsum[idx]:
            idx += 1
        p = particles[idx]
        new_particles.append(Particle2D(p.x, p.y, p.theta, 1.0))
    # Add grounded particles
    for _ in range(n_grounded):
        x = random.uniform(-5, 5)
        y = random.uniform(-5, 5)
        theta = random.uniform(-math.pi, math.pi)
        new_particles.append(Particle2D(x, y, theta, 1.0))
    return new_particles

"""
The motion update is called when the robot has moved. Use this method to move the particles
according to the observed odometry movment. You also should consider uncertainty of the 
movement here and introduce some additional noise in order to avoid collapsing of
the particel distribution to a single position.

Parameter
---------
    particles:  the list of particles to be modified
    dist:       is the euclidean distance between new and old position
    delta:      is the direction the new position is located with respect to the old pose orientation
    beta:       is the difference of the new orientation to the direction of the movement vector

return 
------
    adapted particle list
"""    
def movement_update(particles, dist, delta, beta, noise_std=(0.05, 0.05, 0.02)):
    for p in particles:
        noisy_dist = dist * random.gauss(1.0, noise_std[0])
        noisy_delta = delta + random.gauss(0.0, noise_std[1])
        noisy_beta = beta + random.gauss(0.0, noise_std[2])
        delta_x = math.cos(p.theta - noisy_delta) * noisy_dist
        delta_y = math.sin(p.theta - noisy_delta) * noisy_dist
        delta_theta = -noisy_delta - noisy_beta
        p.x += delta_x
        p.y += delta_y
        p.theta += delta_theta
        # Clip theta to [-pi, pi]
        p.theta = (p.theta + math.pi) % (2 * math.pi) - math.pi
    return particles


"""
The last step is to read out the estimated pose of the robot from the particle set.
You can use the average or any fancy kernel density estimation here in order to
interpolate the position of the weighted particles.

parameter
---------
    particles: the weighted particles before resampling

return
------
    the resulting pose a Pose2D type.
"""
def estimate_pose(particles):
    # Return the pose of the particle with the highest weight
    if not particles:
        return Pose2D()
    best = max(particles, key=lambda p: p.weight)
    pose = Pose2D()
    pose.x = best.x
    pose.y = best.y
    pose.theta = best.theta
    return pose

