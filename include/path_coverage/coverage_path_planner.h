#ifndef PATH_COVERAGE_COVERAGE_PATH_PLANNER_H
#define PATH_COVERAGE_COVERAGE_PATH_PLANNER_H

#include <mutex>
#include <string>
#include <vector>

#include <boost/shared_ptr.hpp>
#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <pluginlib/class_loader.h>
#include <ros/ros.h>

namespace path_coverage
{

/**
 * Global planner which hands a coverage path to the local planner.
 *
 * A goal at the end of the received coverage path is answered with the part of
 * that path which starts at the robot's progress. Every other goal is passed
 * on to a normal global planner (navfn by default).
 */
class CoveragePathPlanner : public nav_core::BaseGlobalPlanner
{
public:
  CoveragePathPlanner();

  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) override;

  bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override;

private:
  void pathReceived(const nav_msgs::Path::ConstPtr& msg);
  void trackProgress(const ros::TimerEvent&);

  // all of these expect mutex_ to be held
  bool isCoverageGoal(const geometry_msgs::PoseStamped& goal) const;
  void updateProgress(double x, double y);
  size_t horizonEnd(size_t from) const;
  size_t indexAhead(size_t from, double length) const;
  bool isBlocked(size_t index) const;
  bool coveragePlan(const geometry_msgs::PoseStamped& start, std::vector<geometry_msgs::PoseStamped>& plan);
  void appendPath(size_t first, size_t last, std::vector<geometry_msgs::PoseStamped>& plan) const;

  bool initialized_;
  costmap_2d::Costmap2DROS* costmap_ros_;

  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> loader_;
  boost::shared_ptr<nav_core::BaseGlobalPlanner> fallback_;

  std::mutex mutex_;
  std::vector<geometry_msgs::PoseStamped> path_;
  std::vector<double> arc_;      // distance along the path of every pose
  std::vector<size_t> corners_;  // indices with a sharp turn, plus the last pose
  size_t progress_;              // never goes backwards
  bool following_;               // the current move_base goal is the coverage path
  bool detouring_;
  size_t approach_;              // where a detour leaves the path
  size_t rejoin_;                // where a detour gets back onto the path
  ros::Time last_request_;

  double search_window_;
  double corner_angle_;
  double corner_switch_distance_;
  double obstacle_check_distance_;
  double rejoin_clearance_;
  double rejoin_radius_;
  double detour_margin_;
  double obstacle_clearance_;
  double blocked_tolerance_;

  ros::Subscriber path_sub_;
  ros::Publisher ack_pub_;
  ros::Publisher plan_pub_;
  ros::Timer progress_timer_;
};

}  // namespace path_coverage

#endif
