# -*- coding: utf-8 -*-
"""student implementation of the mapping procedure
"""
from __future__ import print_function

import numpy as np

from mapping.mapping_utils import (Map, Scan, Observation, Pose2, Point2f,
                                     Size2f, make_gridline_pt2i)


def map_scan(gridmap, scan):
    """Registers the range-scan into the map.

    Parameters
    ----------
    gridmap : Map
        Contains the map which will be updated.
    scan : Scan
        Contains the scan used to update the map.

    Returns
    -------
    new_map : Map
        The updated map.
    points : Tuple of two Lists of Point2i
        Contains the list for invalid and valid range points.
    """
    # Note: Alphabetical numbering (a - c) highlight tasks for visualization
    #       purposes.
    #       The actual tasks are numbered by roman numbers (i - ix).

    # (a)   The following two lists will be used later to plot the scan into
    #       the map as a visual feedback (green and purple cells).
    #       Valid points: within min/max range
    #       Invalid points: within the minimum and maximum angle but out of
    #                       the valid range (max_range, min_range)
    points_valid = []
    points_invalid = []

    # (i)   Get the pose of the sensor from the scan
    sensor_pose = scan.get_sensor_pose()

    # (ii)  Transform the sensor pose into a grid point
    sensor_pt2f = sensor_pose.get_pt2f()
    sensor_grid = gridmap.world2grid(sensor_pt2f)

    # (iii) Process the scan beam by beam
    for i, laser_range in enumerate(scan.ranges):
        # (iv)  Compute the current angle of the beam
        angle = scan.angle_min + i * scan.angle_increment

        # (v)   Compute the hit point in the world frame
        #       The global angle is the sensor's orientation plus the beam angle
        global_angle = sensor_pose.phi + angle
        
        # Section 3.6: Handle sensor range limit (1.5m)
        max_range_limit = 1.5
        effective_range = min(laser_range, max_range_limit)
        exceeds_limit = laser_range > max_range_limit
        
        hit_x = sensor_pose.x + effective_range * np.cos(global_angle)
        hit_y = sensor_pose.y + effective_range * np.sin(global_angle)
        hit_pt2f = Point2f(hit_x, hit_y)
        hit_grid = gridmap.world2grid(hit_pt2f)

        # (vi)  Check if the range is valid (open interval)
        if (laser_range <= scan.range_min) or (laser_range >= scan.range_max):
            # (b) Append invalid range scan to points_invalid
            points_invalid.append(hit_grid)
            continue
        else:
            # (c) Append valid range scan to points_valid
            points_valid.append(hit_grid)

            # (vii) Compute all grid cells between sensor and hit
            gridline = make_gridline_pt2i(sensor_grid, hit_grid)

            # (viii) Update the map: mark free space and hit (or only free if range exceeds limit)
            if len(gridline) > 1:
                for pt in gridline[:-1]:
                    gridmap.update(pt, Observation.miss.value)
            
            # Only mark the final point as hit if the actual range is within the limit
            # If range exceeds 1.5m, only mark free space, not a hit
            if len(gridline) > 0 and not exceeds_limit:
                gridmap.update(gridline[-1], Observation.hit.value)

    return gridmap, (points_valid, points_invalid)
