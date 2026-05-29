# -*- coding: utf-8 -*-
""" DIJKSTRA/A* PSEUDOCODE WITH PRIORITY QUEUE
Line
 0  INITIALIZE:
 1  for all edges (i, j) in E (Edges) where i, j in V (Vertices):
 2     if direct neighbor:
 3        weight(i, j) = 1
 4     elif diagonal:
 5        weight(i, j) = sqrt(2)
 6  for all v in V:
 7     d(v) = infinity  # path_distance
 8     b(v) = NULL  # predecessor
 9  d(v0) = 0  # where v0 in V is start vertex
10  Q = v0  # v0 is in the queue
11
12
13  while not Q.empty() or not found:
14      u = Q.get()  # Q = Q without {u}
15      for all v in neighborhood(u):
16          if d(u) + w(u, v) < d(v):
17            d(v) = d(u) + w(u, v)
18            b(v) = u
19            Q = Q.put(v)
20
"""
from __future__ import print_function

from path_planning.pathplanning_utils import heuristic, Vertex


def dequeue_next(queue, goal):
    """
    Matches Line 14 of the Algorithm.

    As we use a priority queue with cost as primary key, we know that the first
    element in the queue is the one we are looking for. The extraction is also
    the deletion of the first element from the queue.

    Parameters
    ----------
    queue : PriorityQueue of (cost, number, vertex)
        The queue that holds all vertices that still need processing.
    goal : Vertex
        The goal vertex we want to reach.

    Returns
    -------
    next_vertex : Vertex (None if queue is empty)
        The next vertex in the priority queue.
    resign : bool {True, False}
        True if the queue is empty. Goal can't be reached.
    found : bool {True, False}
        True if the new vertex is equal to the goal vertex.

    Examples
    --------
    Queue was not empty and goal has not been found.

    >>> from resources.pathplanning_utils import HeapQueue
    >>> q = HeapQueue()
    >>> goal = Vertex(1, 1)
    >>> start = Vertex(0, 0)
    >>> q.put((0, 0, start))
    >>> a, b, c = dequeue_next(q, goal)
    >>> print(f"next: {a}, resign = {b}, found = {c}")
    next: Vertex(0, 0), resign = False, found = False

    Queue was not empty and goal has been found

    >>> from resources.pathplanning_utils import HeapQueue
    >>> q = HeapQueue()
    >>> goal = Vertex(1, 1)
    >>> q.put((1, 9, goal))
    >>> a, b, c = dequeue_next(q, goal)
    >>> print(f"next: {a}, resign = {b}, found = {c}")
    next: Vertex(1, 1), resign = False, found = True

    Queue is empty and we have to resign (goal can't be found):

    >>> from resources.pathplanning_utils import HeapQueue
    >>> q = HeapQueue()
    >>> goal = Vertex(1, 1)
    >>> a, b, c = dequeue_next(q, goal)
    >>> print(f"next: {a}, resign = {b}, found = {c}")
    next: None, resign = True, found = False
    """
    #   HeapQueue (see utils for more information):
    #   Hint:   Tuple tup in the queue is (cost, n, Vertex)
    #   Hint:   Provides methods empty(), put(tup), tup = get()
    #
    #   Vertex (see utils for more information):
    #   Hint:   Provides variables x and y
    #   Hint:   You can check equality of vertices with "=="
    #
    #
    next_vertex = None
    resign = False
    found = False
    # (i) If queue is empty, we have to resign.
    if queue.empty():
        resign = True
        return None, True, False
    else:
        # (ii) Get the next vertex from the priority queue.
        tup = queue.get()  # (cost, n, Vertex)
        next_vertex = tup[2]
        # (iii) Check if the new vertex is equal to the goal vertex, set found accordingly.
        if next_vertex == goal:
            found = True
        return next_vertex, False, found


def next_successor(current, direction, cost_map, goal, mode):
    """This functions adds the direction to the current node and computes the
    path cost and combined (path + heuristic) cost.

    Parameters
    ----------
    current : Vertex
        The current vertex from the queue from which we create the next
        successor.
    direction : WeightedDirection
        The current direction from the N-neighborhood which creates the
        successor when applied.
    cost_map : numpy.array
        The current state of the map that hold the path cost from the cell
        to the start vertex.
    goal : Vertex
        The Vertex we want to reach.
    mode : string
        A string determining if A* or dijkstra is used when calling the
        heuristic function.

    Returns
    -------
    successor : Vertex
        A new vertex (potential successor).
    path_cost : float
        The path cost from the successor vertex to the start vertex.
    combined_cost : float
        The sum of path cost and heuristic value.

    Examples
    --------

    >>> from resources.pathplanning_utils import WeightedDirection
    >>> import numpy as np
    >>> import sys
    >>> mx = sys.float_info.max
    >>> pred = Vertex(0, 0)
    >>> tr = WeightedDirection(1, 1, 1.4, "upper_right")
    >>> c_map = np.array([[0, 1, mx], [1, mx, mx], [mx, mx, mx]])
    >>> print(c_map)  # top left corner is (0, 0)
    [[  0.00000000e+000   1.00000000e+000   1.79769313e+308]
     [  1.00000000e+000   1.79769313e+308   1.79769313e+308]
     [  1.79769313e+308   1.79769313e+308   1.79769313e+308]]
    >>> goal = Vertex(2, 2)
    >>> a, b, c = next_successor(pred, tr, c_map, goal, "astar")
    >>> print(f"successor: {a}, path_cost: {b}, combined_cost: {c}")
    successor: Vertex(1, 1), path_cost: 1.4, combined_cost: 4.22842712475
    >>> a, b, c = next_successor(pred, tr, c_map, goal, "dijkstra")
    >>> print(f"successor: {a}, path_cost: {b}, combined_cost: {c}")
    successor: Vertex(1, 1), path_cost: 1.4, combined_cost: 1.4
    """
    #   Vertex (see utils for more information):
    #   Hint:   Provides variables x and y
    #   Hint:   You can check equality of vertices with "=="
    #
    #   WeightedDirection (see utils for more information):
    #   Hint:   Provides variables dx, dy and cost. dx and dy are the delta
    #           values in their respective axis and cost of that direction.
    #           dx, dy element of {-1, 0, 1}
    #           cost element of {1, sqrt(2)}
    #
    #   heuristic(start, goal, mode) (see resources.pathplanning_utils
    #   for more information)

    # (v) Apply the movement and add the cost from the direction element to the current vertex from step.
    # Get new coordinates
    new_x = current.x + direction.dx
    new_y = current.y + direction.dy
    successor = Vertex(new_x, new_y)
    # Path cost from start to successor
    path_cost = cost_map[current.x, current.y] + direction.w
    # Combined cost: path cost + heuristic (A*) or just path cost (Dijkstra)
    if mode == "astar":
        combined_cost = path_cost + heuristic(successor, goal, mode)
    else:
        combined_cost = path_cost
    return successor, path_cost, combined_cost


def validate_successor(successor, nav_map):
    """
    This function checks whether the successor is valid (e.g. not out of range
    or anything like that).

    Parameters
    ----------
    successor : Vertex
        The vertex that needs a validation check.
    nav_map : numpy.array
        The map in which the successor must be valid.

    Returns
    -------
    is_valid : bool
        True if the successor is valid within the map.

    Examples
    --------
    >>> import numpy as np
    >>> nav_map = np.array([[0, 0, 1], [0, 0, 1], [1, 1, 1]])
    >>> print(nav_map)  # top left corner is (0, 0)
    [[0 0 1]
     [0 0 1]
     [1 1 1]]
    >>> print(f"valid: {validate_successor(Vertex(0, 0), nav_map)}")
    valid: True
    >>> print(f"valid: {validate_successor(Vertex(2, 2), nav_map)}")
    valid: False
    >>> print(f"valid: {validate_successor(Vertex(-1, 0), nav_map)}")
    valid: False
    >>> print(f"valid: {validate_successor(Vertex(3, 0), nav_map)}")
    valid: False
    >>> print(f"valid: {validate_successor(Vertex(0, -1), nav_map)}")
    valid: False
    >>> print(f"valid: {validate_successor(Vertex(0, 3), nav_map)}")
    valid: False
    """
    # (vi) Verify that the successor vertex is valid
    x_size, y_size = nav_map.shape
    x, y = successor.x, successor.y
    # (vi-i) Check coordinates are within bounds
    if x < 0 or y < 0 or x >= x_size or y >= y_size:
        return False
    # (vi-ii) Check that the nav_map at the coordinates is 0 (=free)
    if nav_map[x, y] != 0:
        return False
    return True


def cheaper(successor, path_cost, cost_map):
    """
    Matches Line 16 of the algorithm.

    Parameters
    ----------
    successor : Vertex
        The current vertex.
    path_cost : float
        The current path cost of successor.
    cost_map : numpy.array
        The map in which the path cost of all vertices is saved.

    Returns
    -------
    is_cheaper : bool
        True if the current cost is smaller than the cost from the cost_map

    Examples
    --------
    >>> import numpy as np
    >>> import sys
    >>> mx = sys.float_info.max
    >>> c_map = np.array([[0, 1, mx], [1, mx, mx], [mx, mx, mx]])
    >>> print(c_map)  # top left corner is (0, 0)
    [[  0.00000000e+000   1.00000000e+000   1.79769313e+308]
     [  1.00000000e+000   1.79769313e+308   1.79769313e+308]
     [  1.79769313e+308   1.79769313e+308   1.79769313e+308]]
    >>> successor = Vertex(1, 1)
    >>> path_cost = 1.4
    >>> print(f"cheaper: {cheaper(successor, path_cost, c_map)}")
    cheaper: True
    >>> successor2 = Vertex(1, 0)
    >>> path_cost2 = 2.4
    >>> print(f"cheaper: {cheaper(successor2, path_cost2, c_map)}")
    cheaper: False
    """
    # (vii) Check whether the computed path cost is cheaper than the value of the cost_map at the coordinates
    x, y = successor.x, successor.y
    if path_cost < cost_map[x, y]:
        return True
    return False
