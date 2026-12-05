#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import json
import os
import subprocess
import tempfile
import threading
import traceback
from math import atan2, ceil, cos, degrees, floor, hypot, pi, radians, sin

import actionlib
import numpy as np
import rospkg
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point as PointMsg, PointStamped, PoseStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from nav_msgs.srv import GetPlan
from shapely.geometry import Point, Polygon
from std_msgs.msg import Header, Int32
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from libs.border_drive import border_calc_path
from libs.clearance import path_length, transformed_check, trim_path
from libs.costmap_cache import CostmapCache
from libs.list_helper import get_angle_of_longest_side_to_horizontal, rotate_points, rotate_polygon
from libs.marker_visualization import MarkerVisualization
from libs.trapezoidal_coverage import calc_paths as trapezoid_calc_paths

try:
    from shapely import contains_xy  # shapely >= 2.0
except ImportError:
    from shapely.vectorized import contains as contains_xy  # shapely 1.x

# Values accepted on the ~command topic (std_msgs/Int32)
CMD_STOP = 0        # cancel the running coverage, keep the zone on screen
CMD_CLEAR_ZONE = 1  # cancel the running coverage and forget the zone/clicked points

DRIVE_DIFF = "diff"
DRIVE_MECANUM = "mecanum"

PLUGIN_NAME = "path_coverage/CoveragePathPlanner"
PATH_SPACING = 0.05  # [m] between the poses of a path given to the plugin
STALL_DISTANCE = 0.15  # [m] moving less than this within ~stall_timeout counts as stuck


class CoverageAborted(Exception):
    """Raised inside the worker thread to unwind a stopped coverage job."""


def distance(a, b):
    return hypot(b[0] - a[0], b[1] - a[1])


def bearing(a, b):
    return atan2(b[1] - a[1], b[0] - a[0])


def angle_diff(a, b):
    return atan2(sin(a - b), cos(a - b))


def yaw_to_quaternion(yaw):
    return Quaternion(*quaternion_from_euler(0, 0, yaw))


def split_segment(start, end, max_length):
    """Points along start->end (excluding start) spaced at most max_length apart."""
    steps = max(1, int(ceil(distance(start, end) / max_length)))
    return [(start[0] + (end[0] - start[0]) * i / float(steps),
             start[1] + (end[1] - start[1]) * i / float(steps))
            for i in range(1, steps + 1)]


class MapDrive(MarkerVisualization):
    def __init__(self):
        rospy.init_node('map_drive')
        MarkerVisualization.__init__(self)
        self.rospack = rospkg.RosPack()

        self.robot_width = rospy.get_param("~robot_width", 0.3)
        self.costmap_max_non_lethal = rospy.get_param("~costmap_max_non_lethal", 70)
        self.boustrophedon_decomposition = rospy.get_param("~boustrophedon_decomposition", True)
        self.border_drive = rospy.get_param("~border_drive", False)
        # Direction of the coverage lanes: "short" = parallel to the shorter side of the drawn zone,
        # "long" = parallel to the longer side, "cell" = follow the longest side of every cell
        self.sweep_direction = str(rospy.get_param("~sweep_direction", "short")).strip().lower()
        if self.sweep_direction not in ("short", "long", "cell"):
            raise ValueError("~sweep_direction must be 'short', 'long' or 'cell', got '%s'"
                             % self.sweep_direction)
        self.sweep_bearing = None  # lane direction of the current zone, set in run_coverage
        self.start_corner = None   # zone corner the coverage starts from, set in run_coverage
        self.base_frame = rospy.get_param("~base_frame", "base_link")

        self.drive_type = str(rospy.get_param("~drive_type", DRIVE_DIFF)).strip().lower()
        if self.drive_type not in (DRIVE_DIFF, DRIVE_MECANUM):
            raise ValueError("~drive_type must be 'diff' or 'mecanum', got '%s'" % self.drive_type)
        # mecanum only: "sweep", "current" or a fixed yaw in degrees
        self.mecanum_heading = str(rospy.get_param("~mecanum_heading", "sweep")).strip().lower()
        if self.mecanum_heading not in ("sweep", "current"):
            float(self.mecanum_heading)  # fail at startup on a typo

        self.close_distance = rospy.get_param("~close_distance", 0.25)
        self.max_segment_length = rospy.get_param("~max_segment_length", 1.0)
        self.waypoint_min_distance = rospy.get_param("~waypoint_min_distance", 0.05)
        self.rotate_threshold = rospy.get_param("~rotate_threshold", 0.35)
        self.max_detour_ratio = rospy.get_param("~max_detour_ratio", 2.0)
        self.max_detour_extra = rospy.get_param("~max_detour_extra", 1.0)
        self.plan_tolerance = rospy.get_param("~plan_tolerance", 0.2)
        # OccupancyGrid costs are 0..100: 99 = inscribed obstacle, 100 = lethal
        self.path_blocked_cost = rospy.get_param("~path_blocked_cost", 99)
        self.return_to_start = rospy.get_param("~return_to_start", True)
        if self.robot_width <= 0 or self.max_segment_length <= 0:
            raise ValueError("~robot_width and ~max_segment_length must be positive")

        # "plugin": move_base follows the whole path through CoveragePathPlanner
        # "goals": one goal per point, works with any global planner
        # "auto": plugin if move_base has it loaded
        self.follow_mode = str(rospy.get_param("~follow_mode", "auto")).strip().lower()
        if self.follow_mode not in ("auto", "plugin", "goals"):
            raise ValueError("~follow_mode must be 'auto', 'plugin' or 'goals'")
        self.finish_tolerance = rospy.get_param("~finish_tolerance", 0.3)
        # give up on a goal if the robot does not get anywhere for this long, 0 = never
        self.stall_timeout = rospy.get_param("~stall_timeout", 25.0)
        self.path_ack = None

        # lock guards the job state and keeps stop/goal/marker operations atomic
        self.lock = threading.RLock()
        self.click_points = []
        self.job_thread = None
        self.stop_event = threading.Event()

        self.global_costmap = CostmapCache("/move_base/global_costmap/costmap")
        self.local_costmap = CostmapCache("/move_base/local_costmap/costmap")
        self.tfBuffer = tf2_ros.Buffer()
        self.tfListener = tf2_ros.TransformListener(self.tfBuffer)

        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for the move_base action server to come up")
        self.move_base.wait_for_server()
        self.move_base_plan = rospy.ServiceProxy('/move_base/make_plan', GetPlan)
        rospy.loginfo("Got move_base action server")

        self.use_plugin = self.detect_plugin()
        self.obstacle_clearance = self.read_clearance()
        self.path_pub = rospy.Publisher("~coverage_path", Path, queue_size=1, latch=True)
        rospy.Subscriber("~coverage_path_ack", Header, self.ack_received)

        rospy.on_shutdown(self.on_shutdown)
        rospy.Subscriber("/clicked_point", PointStamped, self.rviz_point_received)
        # Foxglove publishes a bare Point (no header), so the frame has to be supplied here
        self.clicked_point_frame = rospy.get_param("~clicked_point_frame", "")
        rospy.Subscriber("/clicked_point_foxglove", PointMsg, self.foxglove_point_received)
        rospy.Subscriber("~command", Int32, self.command_received)
        rospy.loginfo("Running in %s mode. Commands on %s: %d = stop, %d = clear zone"
                      % (self.drive_type, rospy.resolve_name("~command"), CMD_STOP, CMD_CLEAR_ZONE))

    def detect_plugin(self):
        """
        Without the plugin, a goal at the end of a path would drive straight
        there and skip the coverage, so check what move_base really uses.
        """
        planner = rospy.get_param("/move_base/base_global_planner", "")
        loaded = planner == PLUGIN_NAME
        if self.follow_mode == "plugin" and not loaded:
            raise RuntimeError("follow_mode is 'plugin' but move_base uses '%s'" % planner)
        use_plugin = loaded and self.follow_mode != "goals"
        if use_plugin:
            frequency = rospy.get_param("/move_base/planner_frequency", 0.0)
            if frequency < 2.0:
                rospy.logwarn("move_base planner_frequency is %.1f Hz, use about 5 Hz for smooth following"
                              % frequency)
            rospy.loginfo("Following paths with %s" % PLUGIN_NAME)
        else:
            rospy.loginfo("Following paths with single goals")
        return use_plugin

    def read_clearance(self):
        """
        Minimum distance from the robot centre to an obstacle on coverage paths. It is read
        from the move_base namespace so this node and the planner plugin use the same value.
        """
        clearance = float(rospy.get_param("/move_base/CoveragePathPlanner/obstacle_clearance", 0.0))
        if clearance <= 0:
            rospy.logwarn("/move_base/CoveragePathPlanner/obstacle_clearance is not set, "
                          "the clearance check is off")
            return 0.0
        rospy.loginfo("Keeping coverage paths %.2f m away from obstacles" % clearance)

        if "TebLocalPlanner" in rospy.get_param("/move_base/base_local_planner", ""):
            teb = rospy.get_param("/move_base/TebLocalPlannerROS", {})
            model = teb.get("footprint_model", {})
            radius = None
            if model.get("type") == "circular":
                radius = model.get("radius")
            elif model.get("type") == "polygon":
                corners = [tuple(v) for v in model.get("vertices", [])]
                if len(corners) >= 3:
                    robot = Polygon(corners)
                    radius = robot.exterior.distance(Point(0.0, 0.0))
            if radius is not None:
                wanted = radius + teb.get("min_obstacle_dist", 0.5)
                if clearance < wanted - 1e-3:
                    rospy.logwarn("obstacle_clearance %.2f m is less than TEB asks for (footprint %.2f m "
                                  "+ min_obstacle_dist), use at least %.2f m" % (clearance, radius, wanted))
        return clearance

    # ---------------------------------------------------------------- callbacks

    def ack_received(self, msg):
        self.path_ack = msg.stamp

    def command_received(self, msg):
        if msg.data == CMD_STOP:
            rospy.logwarn("Stop requested")
            self.stop_job()
        elif msg.data == CMD_CLEAR_ZONE:
            rospy.logwarn("Clear zone requested")
            with self.lock:
                self.stop_job()
                self.click_points = []
                self.visualization_cleanup()
        else:
            rospy.logwarn("Unknown command %d (%d = stop, %d = clear zone)"
                          % (msg.data, CMD_STOP, CMD_CLEAR_ZONE))

    def foxglove_point_received(self, msg):
        """Same as a /clicked_point click, but the message is a Point without a header.
        The point is taken to be in ~clicked_point_frame (default: the global costmap frame)."""
        frame = self.clicked_point_frame
        if not frame:
            grid = self.global_costmap.snapshot()
            if grid is None:
                rospy.logerr("No global costmap, doing nothing.")
                return
            frame = grid.frame_id
        stamped = PointStamped()
        stamped.header.frame_id = frame
        stamped.header.stamp = rospy.Time.now()
        stamped.point = msg
        self.rviz_point_received(stamped)

    def rviz_point_received(self, msg):
        with self.lock:
            # rospy.loginfo("get msg ")
            if self.job_running():
                rospy.logwarn("Coverage is running, point ignored. Send stop or clear zone first.")
                return
            if self.global_costmap.snapshot() is None or self.local_costmap.snapshot() is None:
                rospy.logerr("No global or local costmap, doing nothing.")
                return
            if not self.click_points:
                self.visualization_cleanup()  # remove leftovers of a stopped job
                self.global_frame = msg.header.frame_id
            elif msg.header.frame_id != self.global_frame:
                rospy.logerr("Point is in frame '%s' but the zone uses '%s', point ignored."
                             % (msg.header.frame_id, self.global_frame))
                return

            point = (msg.point.x, msg.point.y)
            closing = len(self.click_points) >= 3 and distance(point, self.click_points[0]) <= self.close_distance
            if not closing:
                self.click_points.append(point)
                self.visualize_area(self.click_points, close=False)
                return

            points, self.click_points = self.click_points, []
            polygon = Polygon(points)
            if not polygon.is_valid or polygon.area <= 0:
                rospy.logerr("Zone is self-intersecting or empty, please click it again.")
                self.visualization_cleanup()
                return
            rospy.loginfo("Creating polygon %s" % str(points))
            self.visualize_area(points, close=True)

            # Coverage runs in its own thread so commands are handled immediately
            self.stop_event = threading.Event()
            self.job_thread = threading.Thread(target=self.run_coverage, args=(polygon, self.stop_event))
            self.job_thread.daemon = True
            self.job_thread.start()

    def job_running(self):
        return self.job_thread is not None and self.job_thread.is_alive() and not self.stop_event.is_set()

    def stop_job(self):
        with self.lock:
            if self.job_running():
                self.stop_event.set()
                # only our own goal, other move_base clients are left alone
                self.move_base.cancel_goal()
                self.clear_plugin_path()

    def clear_plugin_path(self):
        if self.use_plugin:
            path = Path()
            path.header.frame_id = self.global_frame
            path.header.stamp = rospy.Time.now()
            self.path_pub.publish(path)

    def on_shutdown(self):
        rospy.loginfo("Stopping coverage")
        self.stop_job()
        self.visualization_cleanup()

    # --------------------------------------------------------------- job helpers

    def check_stop(self, stop):
        if stop.is_set() or rospy.is_shutdown():
            raise CoverageAborted("stop requested")

    def draw(self, stop, function, *args):
        """Publish markers only while the job is alive, so a cleared zone stays cleared."""
        with self.lock:
            self.check_stop(stop)
            function(*args)

    def robot_pose(self):
        """(x, y, yaw) of the robot in the zone frame."""
        t = self.tfBuffer.lookup_transform(self.global_frame, self.base_frame,
                                           rospy.Time(0), rospy.Duration(1.0)).transform
        q = t.rotation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        return (t.translation.x, t.translation.y, yaw)

    # --------------------------------------------------------------- clearance

    def grid_offset(self, grid):
        """Transform from the zone frame into the frame of a costmap."""
        if grid.frame_id == self.global_frame:
            return (0.0, 0.0, 0.0)
        t = self.tfBuffer.lookup_transform(grid.frame_id, self.global_frame,
                                           rospy.Time(0), rospy.Duration(1.0)).transform
        q = t.rotation
        return (t.translation.x, t.translation.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2])

    def clearance_check(self, *costmaps):
        """is_clear((x, y)) against the current content of all given costmaps."""
        checks = []
        for costmap in costmaps:
            grid = costmap.snapshot()
            checks.append(transformed_check(grid, self.obstacle_clearance, *self.grid_offset(grid)))
        return lambda point: all(check(point) for check in checks)

    def clear_pieces(self, path, is_clear):
        """The parts of a path which keep the obstacle clearance."""
        if self.obstacle_clearance <= 0:
            return [path]
        return trim_path(path, is_clear, max_join=2.5 * self.robot_width, step=PATH_SPACING)

    # ---------------------------------------------------------------- planning

    def zone_sweep_bearing(self, polygon):
        """Bearing of the shorter (or longer) side of the zone's bounding rectangle, in [0, pi)."""
        rect = polygon.minimum_rotated_rectangle
        if not hasattr(rect, "exterior"):
            return None
        p = rect.exterior.coords[:]
        side_a = (p[1][0] - p[0][0], p[1][1] - p[0][1])
        side_b = (p[2][0] - p[1][0], p[2][1] - p[1][1])
        short, long_ = (side_a, side_b) if hypot(*side_a) <= hypot(*side_b) else (side_b, side_a)
        side = short if self.sweep_direction == "short" else long_
        return atan2(side[1], side[0]) % pi

    def run_coverage(self, polygon, stop):
        try:
            self.sweep_bearing = None
            if self.sweep_direction != "cell":
                self.sweep_bearing = self.zone_sweep_bearing(polygon)
                if self.sweep_bearing is not None:
                    rospy.loginfo("Coverage lanes run parallel to the %s side of the zone (%.1f deg)"
                                  % (self.sweep_direction, degrees(self.sweep_bearing)))
            start_pose = self.robot_pose()
            self.start_corner = None
            if self.sweep_bearing is not None:
                # the corner of the zone closest to the robot: coverage starts there and the lanes
                # move away from it
                rect = polygon.minimum_rotated_rectangle
                if hasattr(rect, "exterior"):
                    self.start_corner = min(rect.exterior.coords[:4],
                                            key=lambda c: distance(start_pose[:2], c))
                    rospy.loginfo("Starting from the zone corner nearest to the robot (%.2f, %.2f)"
                                  % self.start_corner)
            if self.boustrophedon_decomposition:
                cells = self.decompose(polygon)
            else:
                cells = [polygon]
            self.check_stop(stop)
            self.cover_cells(cells, start_pose, stop)
            if self.return_to_start:
                rospy.loginfo("Returning to initial position (%.2f, %.2f)" % start_pose[:2])
                self.drive_to(start_pose[:2], start_pose[2], stop)
            rospy.loginfo("Coverage done")
            self.draw(stop, self.visualization_cleanup)
        except CoverageAborted as e:
            rospy.logwarn("Coverage aborted: %s" % e)
        except Exception as e:
            rospy.logerr("Coverage failed: %s: %s" % (type(e).__name__, e))
            with self.lock:
                if not stop.is_set():
                    self.move_base.cancel_goal()

    def decompose(self, polygon):
        """Split the zone into obstacle free cells using the global costmap."""
        grid = self.global_costmap.snapshot()
        res = grid.resolution
        # The costmap is sampled on a lattice that is aligned with the lane direction (zone frame:
        # u across the lanes, v along them), so the cells are straight in that frame and the
        # lanes end up exactly parallel to the sides of the zone. Without a sweep direction the
        # lattice is simply the map axes.
        theta = 0.0 if self.sweep_bearing is None else self.sweep_bearing - pi / 2
        cos_t, sin_t = cos(theta), sin(theta)

        def to_world(u, v):
            return u * cos_t - v * sin_t, u * sin_t + v * cos_t

        zone_uv = [(x * cos_t + y * sin_t, -x * sin_t + y * cos_t) for x, y in polygon.exterior.coords]
        u_origin = floor(min(p[0] for p in zone_uv) / res) * res
        v_origin = floor(min(p[1] for p in zone_uv) / res) * res
        ncols = int(ceil((max(p[0] for p in zone_uv) - u_origin) / res))
        nrows = int(ceil((max(p[1] for p in zone_uv) - v_origin) / res))
        if ncols < 1 or nrows < 1:
            rospy.logerr("Zone is empty.")
            return []

        # Evaluate every lattice point at its centre
        us, vs = np.meshgrid(u_origin + (np.arange(ncols) + 0.5) * res,
                             v_origin + (np.arange(nrows) + 0.5) * res)
        xs, ys = to_world(us, vs)
        cols = np.floor((xs - grid.origin_x) / res).astype(int)
        rows = np.floor((ys - grid.origin_y) / res).astype(int)
        in_grid = (cols >= 0) & (cols < grid.width) & (rows >= 0) & (rows < grid.height)
        inside = contains_xy(polygon, xs, ys)
        if (inside & ~in_grid).any():
            rospy.logwarn("Zone reaches outside the global costmap (%.1f x %.1f m), the outside part is skipped."
                          % (grid.width * res, grid.height * res))
        data = grid.data[np.clip(rows, 0, grid.height - 1), np.clip(cols, 0, grid.width - 1)]
        # unknown (-1), obstacles and cells outside the polygon or the costmap count as occupied
        free = in_grid & inside & (data >= 0) & (data <= self.costmap_max_non_lethal)
        if not free.any():
            rospy.logerr("No free space inside the zone.")
            return []
        # script expects map[x][y] with -1 = free and 0 = occupied
        columns = np.where(free.T, -1, 0).tolist()

        script = os.path.join(self.rospack.get_path('path_coverage'), "scripts/boustrophedon_decomposition.rb")
        with tempfile.NamedTemporaryFile(mode='w', suffix='.json') as ftmp:
            json.dump(columns, ftmp)
            ftmp.flush()
            output = subprocess.check_output([script, ftmp.name], universal_newlines=True, timeout=60)
        if not output.strip():
            raise RuntimeError("boustrophedon_decomposition.rb returned no result")

        cells = []
        for i, cell in enumerate(json.loads(output)):

            if not cell or len(cell) < 3:
                rospy.logwarn("Invalid cell %d: insufficient points", i)
                continue

            cell_polygon = Polygon([
                to_world(u_origin + (p[0] + 0.5) * res, v_origin + (p[1] + 0.5) * res)
                for p in cell
            ])

            if cell_polygon.is_empty:
                continue

            if not cell_polygon.is_valid:
                rospy.logwarn("Invalid polygon geometry in cell %d", i)
                continue

            if cell_polygon.area <= 0:
                continue

            cells.append(cell_polygon)
        rospy.loginfo("Decomposed zone into %d cells" % len(cells))
        return cells

    def plan_cell(self, cell, is_clear=None):
        """
        The regions of one cell, usually just one. Each region has to be covered and is a list
        of candidates (path, sweep_yaw): the sweep can start at either side and run in either
        direction.
        """
        if self.sweep_bearing is not None:
            # the same lane direction in every cell, so the lanes line up across the zone
            angle = self.sweep_bearing - pi / 2
        else:
            angle = get_angle_of_longest_side_to_horizontal(cell)
            if angle is None:
                rospy.logwarn("Cell has no valid longest side")
                return []
            angle += pi / 2  # up/down instead of left/right

        rotated = rotate_polygon(cell, angle)
        sweep_start, sweep_end = rotate_points([(0.0, 0.0), (0.0, 1.0)], -angle)
        sweep_yaw = bearing(sweep_start, sweep_end)

        def candidates(paths):
            result = []
            for path in paths:
                result.append((path, sweep_yaw))
                result.append((path[::-1], sweep_yaw))
            return result

        def world_paths(start_top):
            result = []
            for path in trapezoid_calc_paths(rotated, self.robot_width, start_top):
                path = [tuple(p) for p in rotate_points(path, -angle)]
                if len(path) < 2 or not np.all(np.isfinite(path)):
                    continue
                result.extend([path] if is_clear is None else self.clear_pieces(path, is_clear))
            return result

        bottom = world_paths(False)
        top = world_paths(True)
        if len(bottom) == 1 and len(top) == 1:
            regions = [candidates(bottom + top)]
        else:
            # several regions: each one only needs to be driven once
            regions = [candidates([path]) for path in bottom]
        return [region for region in regions if region]

    def cover_cells(self, cells, start_pose, stop):
        """Start at the zone corner closest to the robot, then work away from it. Among the regions
        that are due, continue with the entry closest to the robot."""
        remaining = []  # (cell number, cell, candidates)
        is_clear = self.clearance_check(self.global_costmap) if self.obstacle_clearance > 0 else None
        for i, cell in enumerate(cells):
            try:
                regions = self.plan_cell(cell, is_clear)
            except Exception:
                rospy.logerr("Skipping cell %d, planning failed:\n%s" % (i, traceback.format_exc()))
                continue
            if not regions:
                rospy.logwarn("Skipping cell %d (%.2f m^2), too small or too close to obstacles"
                              % (i, cell.area))
                continue
            if len(regions) > 1:
                rospy.loginfo("Cell %d is covered in %d parts" % (i, len(regions)))
            remaining.extend((i, cell, region) for region in regions)

        if not remaining:
            rospy.logwarn("Nothing to cover, is the zone smaller than robot_width?")

        # Zone frame: u across the lanes, v along them. The lanes progress away from the start
        # corner, so a region is only entered from the side facing that corner.
        theta = 0.0 if self.sweep_bearing is None else self.sweep_bearing - pi / 2
        direction = 1.0
        if self.start_corner is not None and remaining:
            def across(p):
                return p[0] * cos(theta) + p[1] * sin(theta)
            centre = np.mean([across(p) for _, _, cands in remaining for p in cands[0][0]])
            direction = 1.0 if across(self.start_corner) <= centre else -1.0
        else:
            across = None
        extents = []
        for _, _, candidates in remaining:
            if across is None:
                extents.append((0.0, 0.0))
            else:
                values = [direction * across(p) for p in candidates[0][0]]
                extents.append((min(values), max(values)))

        border_done = set()
        while remaining:
            self.check_stop(stop)
            position = self.robot_pose()[:2]
            pool = list(range(len(remaining)))
            if across is not None:
                # only regions that nothing has to be covered before, i.e. those starting before
                # the earliest ending region is finished
                earliest_end = min(far for _, far in extents)
                pool = [k for k in pool if extents[k][0] <= earliest_end + 1e-6]
            options = []
            for k in pool:
                candidates = remaining[k][2]
                if across is not None:
                    middle = sum(extents[k]) / 2.0
                    near_side = [c for c in candidates if direction * across(c[0][0]) <= middle]
                    candidates = near_side or candidates
                options.extend((k, c) for c in candidates)
            index, (path, sweep_yaw) = min(options, key=lambda item: distance(position, item[1][0][0]))
            extents.pop(index)
            number, cell = remaining.pop(index)[:2]
            rospy.loginfo("Covering cell %d, entry %.2f m away, %d parts left"
                          % (number, distance(position, path[0]), len(remaining)))
            self.cover_cell(cell, path, sweep_yaw, start_pose[2], stop,
                            drive_border=number not in border_done)
            border_done.add(number)

    def heading_for_cell(self, sweep_yaw, start_yaw):
        """Fixed heading used by a mecanum base, None for diff drive."""
        if self.drive_type != DRIVE_MECANUM:
            return None
        if self.mecanum_heading == "current":
            return start_yaw
        if self.mecanum_heading == "sweep":
            # parallel to the sweep lines, whichever direction needs less turning
            current = self.robot_pose()[2]
            return min((sweep_yaw, sweep_yaw + pi), key=lambda yaw: abs(angle_diff(yaw, current)))
        return radians(float(self.mecanum_heading))

    def cover_cell(self, cell, path, sweep_yaw, start_yaw, stop, drive_border=True):
        self.draw(stop, self.visualize_cell, list(cell.exterior.coords))
        heading = self.heading_for_cell(sweep_yaw, start_yaw)
        if heading is not None:
            rospy.loginfo("Holding heading %.0f deg" % degrees(heading))

        paths = [path]
        if self.border_drive and drive_border:
            border = [tuple(p) for p in border_calc_path(cell, self.robot_width)]
            if border:
                # start the border loop at the corner closest to the robot
                position = self.robot_pose()[:2]
                loop = border[:-1]
                first = min(range(len(loop)), key=lambda i: distance(position, loop[i]))
                paths.insert(0, loop[first:] + loop[:first + 1])

        for planned in paths:
            # obstacles may have changed since planning, check again with the latest costmaps
            pieces = [planned]
            if self.obstacle_clearance > 0:
                is_clear = self.clearance_check(self.global_costmap, self.local_costmap)
                pieces = self.clear_pieces(planned, is_clear)
                cut = path_length(planned) - sum(path_length(p) for p in pieces)
                if not pieces:
                    rospy.logwarn("Whole path is too close to obstacles, skipping it")
                elif cut > 0.2:
                    rospy.logwarn("Leaving out about %.1f m of the path, too close to obstacles" % cut)
            for current_path in pieces:
                self.draw(stop, self.visualize_path, current_path)
                self.drive_path(current_path, heading, stop)
                self.draw(stop, self.visualize_path, current_path, False)
        self.draw(stop, self.visualize_cell, list(cell.exterior.coords), False)

    # ----------------------------------------------------------------- driving

    def drive_path(self, path, heading, stop):
        # Transit to the entry point: move_base may take any route around obstacles
        reached = self.drive_to(path[0], heading, stop)
        if not reached and distance(self.robot_pose(), path[0]) > self.finish_tolerance:
            rospy.logwarn("Could not reach the start of this path, skipping it")
            return
        if self.use_plugin:
            self.follow_path(path, heading, stop)
            return
        # Coverage lines: short pieces, so move_base stays close to the straight line
        for start, end in zip(path, path[1:]):
            for target in split_segment(start, end, self.max_segment_length):
                if self.obstacle_clearance > 0 and \
                        not self.clearance_check(self.global_costmap, self.local_costmap)(target):
                    rospy.logwarn("Point (%.2f, %.2f) is now too close to an obstacle, skipping it"
                                  % target[:2])
                    continue
                self.drive_to(target, heading, stop, nominal_start=start)

    def build_path(self, points, heading):
        """Dense nav_msgs/Path. heading None: every pose faces along the path."""
        msg = Path()
        msg.header.frame_id = self.global_frame
        msg.header.stamp = rospy.Time.now()
        corners = [points[0]]
        for point in points[1:]:
            if distance(corners[-1], point) > 1e-3:
                corners.append(point)

        def add(point, yaw):
            pose = PoseStamped()
            pose.header.frame_id = self.global_frame
            pose.pose.position.x, pose.pose.position.y = point[0], point[1]
            pose.pose.orientation = yaw_to_quaternion(yaw if heading is None else heading)
            msg.poses.append(pose)

        for start, end in zip(corners, corners[1:]):
            yaw = bearing(start, end)
            if not msg.poses:
                add(start, yaw)
            for point in split_segment(start, end, PATH_SPACING):
                add(point, yaw)
        return msg

    def follow_path(self, points, heading, stop):
        """One move_base goal for the whole path, the plugin crops it while driving."""
        msg = self.build_path(points, heading)
        if not msg.poses:
            return
        # diff drive turns on the spot towards the first line before following it. This has to
        # happen before the path is published: on a closed loop this goal is also the path end
        if heading is None:
            first = msg.poses[0].pose.orientation
            first_yaw = euler_from_quaternion([first.x, first.y, first.z, first.w])[2]
            pose = self.robot_pose()
            if abs(angle_diff(first_yaw, pose[2])) > self.rotate_threshold:
                self.send_goal(pose[0], pose[1], first_yaw, stop)

        with self.lock:
            self.check_stop(stop)
            self.path_pub.publish(msg)
        # the plugin must have the path before the goal arrives, else navfn drives straight to the end
        deadline = rospy.Time.now() + rospy.Duration(3.0)
        while self.path_ack != msg.header.stamp:
            self.check_stop(stop)
            if rospy.Time.now() > deadline:
                raise RuntimeError("CoveragePathPlanner did not accept the path")
            rospy.sleep(0.05)

        end = msg.poses[-1].pose
        q = end.orientation
        end_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        succeeded = self.send_goal(end.position.x, end.position.y, end_yaw, stop)
        remaining = distance(self.robot_pose(), (end.position.x, end.position.y))
        if succeeded and remaining > self.finish_tolerance:
            rospy.logwarn("Path ended %.2f m early, the rest is probably blocked" % remaining)
        self.clear_plugin_path()

    def drive_to(self, target, heading, stop, nominal_start=None):
        """
        Drive to target. heading None means diff drive: face the direction of travel.
        With nominal_start set this is a coverage line, where long detours are rejected.
        Returns False if the target was skipped or not reached.
        """
        self.check_stop(stop)
        pose = self.robot_pose()
        if distance(pose, target) < self.waypoint_min_distance:
            if heading is not None and abs(angle_diff(heading, pose[2])) > self.rotate_threshold:
                return self.send_goal(pose[0], pose[1], heading, stop)
            return True
        yaw = bearing(pose, target) if heading is None else heading

        plan = self.make_plan(pose, target, yaw)
        if plan is not None:
            if not plan:
                rospy.logwarn("No plan to (%.2f, %.2f), skipping it" % target[:2])
                return False
            if nominal_start is not None:
                points = [(p.pose.position.x, p.pose.position.y) for p in plan]
                length = sum(distance(a, b) for a, b in zip(points, points[1:]))
                # measured from the real position, which differs after a skipped point
                direct = distance(pose, target)
                limit = max(direct * self.max_detour_ratio, direct + self.max_detour_extra)
                if length > limit:
                    rospy.logwarn("Plan to (%.2f, %.2f) is %.1f m for a %.1f m move, skipping it"
                                  % (target[0], target[1], length, direct))
                    return False
                target = self.clip_to_free_space(pose, points, target)
                if target is None or distance(pose, target) < self.waypoint_min_distance:
                    rospy.logwarn("Way is blocked, skipping point")
                    return False
                if heading is None:
                    yaw = bearing(pose, target)

        # diff drive turns on the spot first, so the following move is a straight line
        if heading is None and abs(angle_diff(yaw, pose[2])) > self.rotate_threshold:
            self.send_goal(pose[0], pose[1], yaw, stop)
        return self.send_goal(target[0], target[1], yaw, stop)

    def make_plan(self, pose, target, yaw):
        """Poses of the move_base plan, [] if unreachable, None if the service failed."""
        start = PoseStamped()
        start.header.frame_id = self.global_frame
        start.pose.position.x, start.pose.position.y = pose[0], pose[1]
        start.pose.orientation = yaw_to_quaternion(pose[2])
        goal = PoseStamped()
        goal.header.frame_id = self.global_frame
        goal.pose.position.x, goal.pose.position.y = target[0], target[1]
        goal.pose.orientation = yaw_to_quaternion(yaw)
        try:
            return self.move_base_plan(start, goal, self.plan_tolerance).plan.poses
        except rospy.ServiceException as e:
            rospy.logwarn("make_plan failed (%s), sending the goal unchecked" % e)
            return None

    def clip_to_free_space(self, pose, points, target):
        """
        Follow the plan through the local costmap. Returns target if the way is free,
        else the last free point before the obstacle (None if there is none).
        """
        grid = self.local_costmap.snapshot()
        offset_x, offset_y, offset_yaw = 0.0, 0.0, 0.0
        if grid.frame_id != self.global_frame:
            t = self.tfBuffer.lookup_transform(grid.frame_id, self.global_frame,
                                               rospy.Time(0), rospy.Duration(1.0)).transform
            q = t.rotation
            offset_x, offset_y = t.translation.x, t.translation.y
            offset_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

        last_free = None
        for x, y in points:
            cost = grid.cost_at(offset_x + x * cos(offset_yaw) - y * sin(offset_yaw),
                                offset_y + x * sin(offset_yaw) + y * cos(offset_yaw))
            if cost is None:
                break  # left the local costmap, nothing known beyond
            if cost >= self.path_blocked_cost:
                if distance(pose, (x, y)) <= 2 * grid.resolution:
                    continue  # robot already stands next to an obstacle
                return last_free
            last_free = (x, y)
        return target

    def send_goal(self, x, y, yaw, stop):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.global_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation = yaw_to_quaternion(yaw)
        # under the lock a stop can not slip in between the check and the send
        with self.lock:
            self.check_stop(stop)
            rospy.loginfo("Moving to (%.2f, %.2f, %.0f deg)" % (x, y, degrees(yaw)))
            self.move_base.send_goal(goal)

        anchor, anchor_time = self.robot_pose(), rospy.Time.now()
        while not self.move_base.wait_for_result(rospy.Duration(0.1)):
            self.check_stop(stop)
            if self.stall_timeout <= 0:
                continue
            pose = self.robot_pose()
            if distance(pose, anchor) > STALL_DISTANCE:
                anchor, anchor_time = pose, rospy.Time.now()
            elif (rospy.Time.now() - anchor_time).to_sec() > self.stall_timeout:
                # our own cancel, so this must not end the job like a cancel by someone else
                rospy.logwarn("No progress for %.0f s, giving up on (%.2f, %.2f)"
                              % (self.stall_timeout, x, y))
                with self.lock:
                    self.check_stop(stop)
                    self.move_base.cancel_goal()
                self.move_base.wait_for_result(rospy.Duration(2.0))
                self.check_stop(stop)
                return False
        self.check_stop(stop)

        state = self.move_base.get_state()
        if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
            # e.g. a 2D Nav Goal from RViz: do not fight for control of the robot
            raise CoverageAborted("goal was cancelled or replaced by someone else")
        if state != GoalStatus.SUCCEEDED:
            rospy.logerr("The base failed moving to (%.2f, %.2f)" % (x, y))
        return state == GoalStatus.SUCCEEDED


if __name__ == "__main__":
    MapDrive()
    rospy.spin()
