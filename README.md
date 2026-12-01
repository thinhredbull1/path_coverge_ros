# Path Coverage for ROS

Path coverage is needed for applications like cleaning or mowing where an environment must be fully covered by a robot.
This ROS package executes a coverage path for a given area. The area to cover is given by a polygon which points are set from RViz with "Publish Point". When a successive point equals the first point the area of the polygon is 
divided into cells by an algorithm which resembles the output of the Boustrophedon Cellular Decomposition, so each cell can be covered with simple back and forth motions. The resulting goal points are then given to the navigation stack:

![path coverage demonstration](https://gitlab.com/Humpelstilzchen/path_coverage_ros/-/raw/master/images/path_coverage.gif)

## Requirements
- ROS1 Noetic with configured navigation stack that is tuned to drive close to obstacles and to follow a given goal as straight as possible.
- rospy - as the main script is written in Python 3 
- python-shapely
- python-numpy
- ruby for the Boustrophedon Decomposition

## Usage
1. Start the navigation stack for your robot with move\_base
2. Launch path coverage:

    roslaunch path\_coverage path\_coverage.launch
3. Open RViz, add a *Marker plugin* and set the topic to "path\_coverage\_marker"
4. On the map in RViz, think of a region that you like the robot to cover
5. Click *Publish Point* at the top of RViz
6. Click a single corner of n corners of the region
7. Repeat step 5 and 6 above for n times. After that you'll see a polygon with n corners.
8. The position of the final point should be within `close_distance` of the first
9. When the closing point is detected the robot starts to cover the area

## Stop and clear
Publish a `std_msgs/Int32` on `/path_coverage/command`:

| data | action |
|------|--------|
| 0 | Stop: cancel the running coverage, the zone stays visible |
| 1 | Clear zone: stop, forget all clicked points and remove the markers |

    rostopic pub -1 /path_coverage/command std_msgs/Int32 "data: 0"
    rostopic pub -1 /path_coverage/command std_msgs/Int32 "data: 1"

A stopped coverage can not be resumed, click a new zone instead. Clicks are ignored while a coverage is running. A goal from another source (e.g. RViz "2D Nav Goal") also aborts the coverage.

## Mecanum robots

    roslaunch path_coverage path_coverage.launch drive_type:=mecanum mecanum_heading:=sweep

`diff` turns on the spot to face each point. `mecanum` keeps a fixed heading and translates (strafes) between points. `mecanum_heading` is `sweep` (parallel to the sweep lines of each cell), `current` (heading at start) or a yaw in degrees in the zone frame.

The local planner has to be configured as holonomic. For TebLocalPlannerROS:

* `max_vel_y` and `acc_lim_y` greater than 0
* `weight_kinematics_nh` about 1
* `max_vel_x_backwards` large enough to drive a line backwards, because the heading does not flip between lines

For both drive types `xy_goal_tolerance` should be smaller than `robot_width`, otherwise the step to the next line counts as already reached.

## Smooth following with the global planner plugin
`path_coverage/CoveragePathPlanner` is a `move_base` global planner. The node sends one goal per cell, and the plugin gives the local planner the coverage path, cropped at the robot position. All other goals are planned by navfn as before.

1. Build the package (`catkin build path_coverage`).
2. In your `move_base` launch, **after** your own parameter files, add:

        <rosparam file="$(find path_coverage)/config/coverage_planner.yaml" command="load"/>
        <!-- one of these two -->
        <rosparam file="$(find path_coverage)/config/coverage_planner_diff.yaml" command="load"/>
        <!-- <rosparam file="$(find path_coverage)/config/coverage_planner_mecanum.yaml" command="load"/> -->

3. Restart `move_base`, then start path coverage. The log shows "Following paths with path_coverage/CoveragePathPlanner".

`follow_mode`: `auto` (default, plugin if `move_base` uses it), `plugin`, or `goals` (one goal per point).

The yaml files contain TEB settings which also change normal navigation. They were tuned in a simple kinematic simulation, check them on the robot.

* The plan ends shortly behind the next corner, so the local planner does not cut across neighbouring lanes.
* Topics: `/path_coverage/coverage_path` (nav_msgs/Path) and the cropped plan on `/move_base/CoveragePathPlanner/plan` (show it in RViz).
* Obstacles: if the current lane is blocked within `obstacle_check_distance`, the plugin follows it up to `detour_margin` before the obstacle, then uses navfn to rejoin the path behind it. The skipped part is not revisited. Tight places can make the local planner give up on the rest of a cell.
* With TEB, `min_obstacle_dist` and `footprint_model` decide how close to obstacles the robot can cover.
* Clearance: `CoveragePathPlanner/obstacle_clearance` in `config/coverage_planner_<drive_type>.yaml` is the minimum distance from the robot centre to an obstacle cell. The node cuts closer parts out of coverage paths, both when planning and again before driving each path, and the plugin treats them as blocked (minus `blocked_tolerance`). Keep it at least as large as TEB's footprint inscribed radius plus `min_obstacle_dist`, and change both together. The cut parts are not covered. Transit moves and navfn detours are not checked. The node gives up on a goal if the robot moves less than 0.15 m within `~stall_timeout` (25 s, 0 = never). Changes need a restart of `move_base` and the node; changes to the plugin also need `catkin build path_coverage`.

## ROS2 Version
See [BirfenArge/path_coverage](https://github.com/BirfenArge/path_coverage)

## ROS Nodes
### path\_coverage\_node.py
The node that executes the Boustrophedon Decomposition, calculates the back and forth motions and sends them to move\_base.

#### Subscribed Topics
* "/clicked\_point" - Clicked point from RViz
* "/move\_base/global\_costmap/costmap" and "..._updates" - To split the zone around obstacles
* "/move\_base/local\_costmap/costmap" and "..._updates" - To detect obstacles in path
* "~command" (std_msgs/Int32) - 0 = stop, 1 = clear zone

#### Published Topics
#### Actions Called
* "move\_base" - To execute the path

#### Services Called
* "/move\_base/make\_plan" - To check the path before execution

### Parameters
* boustrophedon\_decomposition (bool, default: true)

> Whether to execute the Boustrophedon Cellular Decomposition or just do back and forth motions.

* border\_drive (bool, default: false)

> Whether to drive around the cell first before doing back and forth motions.

* robot\_width (float, default: 0.3)

> Width of each path

* costmap\_max\_non\_lethal (float, default: 70)

> Maximum costmap value to consider free

* base\_frame (string, default: "base\_link")

> The robots base frame

* drive\_type (string, default: "diff"), mecanum\_heading (string, default: "sweep")

> See "Mecanum robots".

* close\_distance (float, default: 0.25) - A click this close to the first point closes the zone
* max\_segment\_length (float, default: 1.0) - Coverage lines are sent in pieces of this length
* max\_detour\_ratio (float, default: 2.0), max\_detour\_extra (float, default: 1.0) - On coverage lines a point is skipped if the plan is longer than max(distance \* ratio, distance + extra)
* waypoint\_min\_distance (float, default: 0.05) - Closer points are not sent
* rotate\_threshold (float, default: 0.35 rad) - Smaller heading errors need no separate turn
* plan\_tolerance (float, default: 0.2) - Tolerance passed to make\_plan
* path\_blocked\_cost (int, default: 99) - Local costmap value which blocks the way (0..100)
* return\_to\_start (bool, default: true)

## Additional notes
It is recommended to set the following parameters of move base to false for the make\_plan service to work correctly with this node:

* make\_plan\_clear\_costmap

* make\_plan\_add\_unreachable\_goal

## Author
UNSUPPORTED - try Full Coverage Path Planner or Open Navigation's Nav2 Complete Coverage instead (see Related Notes).

## License/Copyright
LGPL

## TODO
* The areas to cover needs to be ordered more intelligently (travelling salesman problem)
* Check global planner performance improvement with https://discourse.ros.org/t/global-planner-goal-tolerance/19013

## Related Nodes
* [automow\_planning](https://github.com/Auburn-Automow/au_automow_common/tree/master/automow_planning) - Not maintained
* [boustrophedon\_planner](https://github.com/Greenzie/boustrophedon_planner) - Missing client to execute the plan
* [polygon\_coverage\_planning](https://github.com/ethz-asl/polygon_coverage_planning) - Requires .Net/Mono. Using the paramter wall\_distance for buffer zones fails when it changes the topology (Issue 33)
* [full\_coverage\_path\_planner](https://github.com/nobleo/full_coverage_path_planner) - Spiral plan, good move\_base integration with custom global planner
* [Fields2Cover](https://github.com/Fields2Cover/Fields2Cover)
* [slic3r\_coverage\_planner](https://github.com/ClemensElflein/slic3r_coverage_planner/)
* [ROS2\_Open\ Navigations\ Nav2\ Complete\ Coverage](https://github.com/open-navigation/opennav_coverage)
