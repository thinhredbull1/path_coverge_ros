#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Keeps coverage paths a minimum distance away from lethal costmap cells."""

from math import ceil, cos, floor, hypot, sin

import numpy as np

LETHAL = 100  # OccupancyGrid value of a real obstacle cell, 99 and below is inflation


def is_point_clear(grid, x, y, clearance):
    """
    False if the centre of a lethal cell is closer than clearance to (x, y), both in the
    grid frame. Nothing is known outside the grid, that counts as clear.
    The CoveragePathPlanner plugin uses the same rule.
    """
    reach = int(ceil(clearance / grid.resolution)) + 1
    col = int(floor((x - grid.origin_x) / grid.resolution))
    row = int(floor((y - grid.origin_y) / grid.resolution))
    col0, col1 = max(col - reach, 0), min(col + reach + 1, grid.width)
    row0, row1 = max(row - reach, 0), min(row + reach + 1, grid.height)
    if col1 <= col0 or row1 <= row0:
        return True
    rows, cols = np.nonzero(grid.data[row0:row1, col0:col1] >= LETHAL)
    if not len(rows):
        return True
    dx = grid.origin_x + (cols + col0 + 0.5) * grid.resolution - x
    dy = grid.origin_y + (rows + row0 + 0.5) * grid.resolution - y
    return bool(np.min(dx * dx + dy * dy) >= clearance * clearance)


def transformed_check(grid, clearance, offset_x=0.0, offset_y=0.0, offset_yaw=0.0):
    """is_clear((x, y)) for a grid whose frame is offset from the frame of the points."""
    def is_clear(point):
        x, y = point[0], point[1]
        return is_point_clear(grid, offset_x + x * cos(offset_yaw) - y * sin(offset_yaw),
                              offset_y + x * sin(offset_yaw) + y * cos(offset_yaw), clearance)
    return is_clear


def samples(start, end, step):
    """Points along start->end, excluding start, at most step apart."""
    count = max(1, int(ceil(hypot(end[0] - start[0], end[1] - start[1]) / step)))
    return [(start[0] + (end[0] - start[0]) * i / float(count),
             start[1] + (end[1] - start[1]) * i / float(count))
            for i in range(1, count + 1)]


def path_length(path):
    return sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def trim_path(path, is_clear, max_join, step=0.05, min_length=0.05):
    """
    Cut the parts of a path which are not clear. Returns a list of paths in driving order.
    Two remaining parts stay one path if the straight move between them is clear and not
    longer than max_join, e.g. when two neighbouring lane ends were shortened.
    """
    if len(path) < 2:
        return []
    # (point, True if it is a corner of the original path)
    dense = [(tuple(path[0]), True)]
    for start, end in zip(path, path[1:]):
        points = samples(start, end, step)
        dense.extend((point, False) for point in points[:-1])
        dense.append((tuple(end), True))

    runs, run = [], []
    for item in dense:
        if is_clear(item[0]):
            run.append(item)
        elif run:
            runs.append(run)
            run = []
    if run:
        runs.append(run)

    pieces = []
    for run in runs:
        # keep only the ends of the run and the original corners
        points = [point for i, (point, corner) in enumerate(run)
                  if corner or i == 0 or i == len(run) - 1]
        if pieces:
            last, first = pieces[-1][-1], points[0]
            if hypot(first[0] - last[0], first[1] - last[1]) <= max_join \
                    and all(is_clear(p) for p in samples(last, first, step)):
                pieces[-1].extend(points)
                continue
        pieces.append(points)
    return [piece for piece in pieces if len(piece) >= 2 and path_length(piece) >= min_length]
