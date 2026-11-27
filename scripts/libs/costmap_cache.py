#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Keeps a costmap_2d OccupancyGrid up to date, including incremental updates."""

import threading
from math import atan2, cos, floor, sin

import numpy as np
import rospy
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid


class Grid:
    """Snapshot of a costmap. data is indexed [row (y), column (x)]."""

    def __init__(self, frame_id, resolution, origin_x, origin_y, data):
        self.frame_id = frame_id
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = data
        self.height, self.width = data.shape

    def cost_at(self, x, y):
        """Cost of the cell containing (x, y), or None if outside the map."""
        col = int(floor((x - self.origin_x) / self.resolution))
        row = int(floor((y - self.origin_y) / self.resolution))
        if 0 <= col < self.width and 0 <= row < self.height:
            return int(self.data[row, col])
        return None


class CostmapCache:
    """
    costmap_2d only republishes the full grid when its size or origin changes,
    all other changes arrive on <topic>_updates. Both are needed to be current.
    """

    def __init__(self, topic):
        self._lock = threading.Lock()
        self._grid = None
        rospy.Subscriber(topic, OccupancyGrid, self._full_received, queue_size=1)
        rospy.Subscriber(topic + "_updates", OccupancyGridUpdate, self._update_received, queue_size=20)

    def _full_received(self, msg):
        info = msg.info
        data = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        grid = Grid(msg.header.frame_id, info.resolution,
                    info.origin.position.x, info.origin.position.y, data)
        with self._lock:
            self._grid = grid

    def _update_received(self, msg):
        with self._lock:
            grid = self._grid
            if grid is None or msg.x < 0 or msg.y < 0 \
                    or msg.x + msg.width > grid.width or msg.y + msg.height > grid.height:
                return
            patch = np.array(msg.data, dtype=np.int8).reshape(msg.height, msg.width)
            grid.data[msg.y:msg.y + msg.height, msg.x:msg.x + msg.width] = patch

    def snapshot(self):
        """Consistent copy of the current costmap, or None if none was received."""
        with self._lock:
            grid = self._grid
            if grid is None:
                return None
            return Grid(grid.frame_id, grid.resolution, grid.origin_x, grid.origin_y, grid.data.copy())
