#include <path_coverage/coverage_path_planner.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <costmap_2d/cost_values.h>
#include <pluginlib/class_list_macros.h>
#include <std_msgs/Header.h>

PLUGINLIB_EXPORT_CLASS(path_coverage::CoveragePathPlanner, nav_core::BaseGlobalPlanner)

namespace path_coverage
{
namespace
{
double distance(const geometry_msgs::PoseStamped& a, const geometry_msgs::PoseStamped& b)
{
  return std::hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y);
}

double heading(const geometry_msgs::PoseStamped& a, const geometry_msgs::PoseStamped& b)
{
  return std::atan2(b.pose.position.y - a.pose.position.y, b.pose.position.x - a.pose.position.x);
}
}  // namespace

CoveragePathPlanner::CoveragePathPlanner()
  : initialized_(false), costmap_ros_(nullptr), loader_("nav_core", "nav_core::BaseGlobalPlanner"),
    progress_(0), following_(false), detouring_(false), approach_(0), rejoin_(0)
{
}

void CoveragePathPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros)
{
  if (initialized_)
    return;
  costmap_ros_ = costmap_ros;

  ros::NodeHandle private_nh("~/" + name);
  std::string path_topic, fallback_type;
  private_nh.param<std::string>("path_topic", path_topic, "/path_coverage/coverage_path");
  private_nh.param<std::string>("fallback_planner", fallback_type, "navfn/NavfnROS");
  private_nh.param("search_window", search_window_, 0.4);
  private_nh.param("corner_angle", corner_angle_, 0.78);
  private_nh.param("corner_switch_distance", corner_switch_distance_, 0.3);
  private_nh.param("obstacle_check_distance", obstacle_check_distance_, 0.6);
  private_nh.param("rejoin_clearance", rejoin_clearance_, 0.3);
  private_nh.param("rejoin_radius", rejoin_radius_, 0.25);
  private_nh.param("detour_margin", detour_margin_, 0.2);
  private_nh.param("obstacle_clearance", obstacle_clearance_, 0.0);
  private_nh.param("blocked_tolerance", blocked_tolerance_, 0.05);

  // the fallback keeps its usual parameter namespace, e.g. ~/NavfnROS
  fallback_ = loader_.createInstance(fallback_type);
  fallback_->initialize(loader_.getName(fallback_type), costmap_ros);

  ros::NodeHandle nh;
  ack_pub_ = nh.advertise<std_msgs::Header>(path_topic + "_ack", 1, true);
  plan_pub_ = private_nh.advertise<nav_msgs::Path>("plan", 1);
  path_sub_ = nh.subscribe(path_topic, 1, &CoveragePathPlanner::pathReceived, this);
  progress_timer_ = nh.createTimer(ros::Duration(0.05), &CoveragePathPlanner::trackProgress, this);

  initialized_ = true;
  ROS_INFO("CoveragePathPlanner ready, listening on %s, other goals use %s", path_topic.c_str(),
           fallback_type.c_str());
  ROS_INFO("CoveragePathPlanner obstacle_clearance %.2f m (tolerance %.2f m)", obstacle_clearance_,
           blocked_tolerance_);
}

void CoveragePathPlanner::pathReceived(const nav_msgs::Path::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  path_.clear();
  arc_.clear();
  corners_.clear();
  progress_ = 0;
  following_ = false;
  detouring_ = false;

  if (!msg->poses.empty() && msg->header.frame_id != costmap_ros_->getGlobalFrameID())
  {
    ROS_ERROR("Coverage path is in frame '%s' but the global costmap uses '%s', path rejected",
              msg->header.frame_id.c_str(), costmap_ros_->getGlobalFrameID().c_str());
    return;
  }

  path_ = msg->poses;
  for (size_t i = 0; i < path_.size(); ++i)
  {
    path_[i].header.frame_id = msg->header.frame_id;
    arc_.push_back(i == 0 ? 0.0 : arc_.back() + distance(path_[i - 1], path_[i]));
  }
  for (size_t i = 1; i + 1 < path_.size(); ++i)
  {
    const double turn = heading(path_[i], path_[i + 1]) - heading(path_[i - 1], path_[i]);
    if (std::fabs(std::atan2(std::sin(turn), std::cos(turn))) > corner_angle_)
      corners_.push_back(i);
  }
  if (!path_.empty())
    corners_.push_back(path_.size() - 1);

  // tells the sender that this path can be used now
  ack_pub_.publish(msg->header);
}

bool CoveragePathPlanner::isCoverageGoal(const geometry_msgs::PoseStamped& goal) const
{
  return !path_.empty() && distance(goal, path_.back()) < 0.02;
}

/**
 * The plan ends at the first corner which is still more than
 * corner_switch_distance ahead. This way the local planner never sees two
 * neighbouring lanes at once and can not jump or cut between them.
 */
size_t CoveragePathPlanner::horizonEnd(size_t from) const
{
  for (size_t corner : corners_)
    if (corner > from && arc_[corner] - arc_[from] > corner_switch_distance_)
      return corner;
  return path_.size() - 1;
}

size_t CoveragePathPlanner::indexAhead(size_t from, double length) const
{
  size_t i = from;
  while (i + 1 < path_.size() && arc_[i] - arc_[from] < length)
    ++i;
  return i;
}

/** Closest pose, searched only a short way ahead so progress can not skip lanes. */
void CoveragePathPlanner::updateProgress(double x, double y)
{
  size_t last = std::min(indexAhead(progress_, search_window_), horizonEnd(progress_));
  if (detouring_)  // the robot leaves the path here, do not run ahead into the obstacle
    last = std::max(progress_, std::min(last, approach_));
  double best = std::numeric_limits<double>::max();
  size_t best_index = progress_;
  for (size_t i = progress_; i <= last; ++i)
  {
    const double d = std::hypot(path_[i].pose.position.x - x, path_[i].pose.position.y - y);
    if (d < best)
    {
      best = d;
      best_index = i;
    }
  }
  progress_ = best_index;
}

/** The local planner moves much faster than planner_frequency, so track progress here. */
void CoveragePathPlanner::trackProgress(const ros::TimerEvent&)
{
  geometry_msgs::PoseStamped robot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // stop tracking when move_base no longer asks for this path
    if (!following_ || (ros::Time::now() - last_request_).toSec() > 3.0)
      return;
  }
  if (!costmap_ros_->getRobotPose(robot))
    return;

  std::lock_guard<std::mutex> lock(mutex_);
  if (!following_ || path_.empty())
    return;
  if (detouring_ && distance(robot, path_[rejoin_]) < rejoin_radius_)
  {
    progress_ = rejoin_;
    detouring_ = false;
    ROS_INFO("Back on the coverage path");
  }
  else
    updateProgress(robot.pose.position.x, robot.pose.position.y);
}

/** True if the robot centre can not be at this pose. Unknown space counts as free. */
bool CoveragePathPlanner::isBlocked(size_t index) const
{
  const costmap_2d::Costmap2D* costmap = costmap_ros_->getCostmap();
  unsigned int mx, my;
  if (!costmap->worldToMap(path_[index].pose.position.x, path_[index].pose.position.y, mx, my))
    return false;  // outside of a rolling window: nothing known
  const unsigned char cost = costmap->getCost(mx, my);
  if (cost != costmap_2d::NO_INFORMATION && cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    return true;

  // same rule as libs/clearance.py: no obstacle cell centre closer than the clearance.
  // The tolerance stops costmap noise from starting detours on lanes planned at the limit
  const double radius = obstacle_clearance_ - blocked_tolerance_;
  if (radius <= 0.0)
    return false;
  const int reach = static_cast<int>(std::ceil(radius / costmap->getResolution())) + 1;
  const int size_x = static_cast<int>(costmap->getSizeInCellsX());
  const int size_y = static_cast<int>(costmap->getSizeInCellsY());
  const int cx = static_cast<int>(mx), cy = static_cast<int>(my);
  for (int y = std::max(cy - reach, 0); y <= std::min(cy + reach, size_y - 1); ++y)
    for (int x = std::max(cx - reach, 0); x <= std::min(cx + reach, size_x - 1); ++x)
    {
      if (costmap->getCost(x, y) != costmap_2d::LETHAL_OBSTACLE)
        continue;
      double wx, wy;
      costmap->mapToWorld(x, y, wx, wy);
      if (std::hypot(wx - path_[index].pose.position.x, wy - path_[index].pose.position.y) < radius)
        return true;
    }
  return false;
}

void CoveragePathPlanner::appendPath(size_t first, size_t last,
                                     std::vector<geometry_msgs::PoseStamped>& plan) const
{
  plan.insert(plan.end(), path_.begin() + first, path_.begin() + last + 1);
}

bool CoveragePathPlanner::coveragePlan(const geometry_msgs::PoseStamped& start,
                                       std::vector<geometry_msgs::PoseStamped>& plan)
{
  updateProgress(start.pose.position.x, start.pose.position.y);

  boost::unique_lock<costmap_2d::Costmap2D::mutex_t> costmap_lock(*costmap_ros_->getCostmap()->getMutex());

  // first blocked pose a short way ahead. Only the part given to the local planner is
  // checked: an obstacle on a later lane must not cut off the rest of the current one
  const size_t check_end = std::min(indexAhead(progress_, obstacle_check_distance_), horizonEnd(progress_));
  size_t blocked = progress_;
  while (blocked <= check_end && !isBlocked(blocked))
    ++blocked;
  const bool obstacle = blocked <= check_end;

  if (!obstacle)
  {
    detouring_ = false;
    appendPath(progress_, horizonEnd(progress_), plan);
    return true;
  }

  // first pose after the obstacle which is followed by enough free path
  size_t free_from = blocked;
  bool found = false;
  size_t rejoin = 0;
  bool in_free_run = false;
  for (size_t i = blocked; i < path_.size(); ++i)
  {
    if (isBlocked(i))
    {
      in_free_run = false;
      continue;
    }
    if (!in_free_run)
    {
      in_free_run = true;
      free_from = i;
    }
    if (arc_[i] - arc_[free_from] >= rejoin_clearance_ || i + 1 == path_.size())
    {
      rejoin = i;
      found = true;
      break;
    }
  }

  if (found)
  {
    // stay on the path until shortly before the obstacle, then go around
    size_t approach = progress_;
    while (approach + 1 < blocked && arc_[blocked] - arc_[approach + 1] >= detour_margin_)
      ++approach;
    geometry_msgs::PoseStamped from = start;
    if (approach > progress_)
    {
      from = path_[approach];
      from.header.stamp = start.header.stamp;
    }

    std::vector<geometry_msgs::PoseStamped> detour;
    geometry_msgs::PoseStamped target = path_[rejoin];
    target.header.stamp = start.header.stamp;
    if (fallback_->makePlan(from, target, detour) && !detour.empty())
    {
      if (!detouring_ || rejoin != rejoin_)
        ROS_WARN("Coverage path blocked, going around (%.1f m of the path)", arc_[rejoin] - arc_[progress_]);
      detouring_ = true;
      approach_ = approach;
      rejoin_ = rejoin;
      // keep the heading of the path while going around (TEB replaces it unless
      // global_plan_overwrite_orientation is off, as used for mecanum)
      for (auto& pose : detour)
        pose.pose.orientation = target.pose.orientation;
      if (approach > progress_)
        appendPath(progress_, approach, plan);
      plan.insert(plan.end(), detour.begin(), detour.end());
      const size_t end = horizonEnd(rejoin);
      if (end > rejoin)
        appendPath(rejoin + 1, end, plan);
      return true;
    }
  }

  // no way around: drive as far as the path is free
  detouring_ = false;
  if (blocked <= progress_ + 1)
  {
    ROS_WARN_THROTTLE(2.0, "Coverage path blocked and there is no way around");
    return false;
  }
  appendPath(progress_, std::min(blocked - 1, horizonEnd(progress_)), plan);
  return true;
}

bool CoveragePathPlanner::makePlan(const geometry_msgs::PoseStamped& start,
                                   const geometry_msgs::PoseStamped& goal,
                                   std::vector<geometry_msgs::PoseStamped>& plan)
{
  if (!initialized_)
  {
    ROS_ERROR("CoveragePathPlanner is not initialized");
    return false;
  }
  plan.clear();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    following_ = isCoverageGoal(goal);
    if (following_)
    {
      last_request_ = ros::Time::now();
      if (!coveragePlan(start, plan))
        return false;
      nav_msgs::Path msg;
      msg.header.frame_id = costmap_ros_->getGlobalFrameID();
      msg.header.stamp = ros::Time::now();
      msg.poses = plan;
      for (auto& pose : plan)
        pose.header.stamp = msg.header.stamp;
      plan_pub_.publish(msg);
      return true;
    }
  }
  if (!fallback_->makePlan(start, goal, plan))
    return false;
  // navfn leaves the orientations empty. Face along the plan, so that normal goals also
  // work with global_plan_overwrite_orientation off. The goal orientation is kept.
  for (size_t i = 0; i + 1 < plan.size(); ++i)
  {
    const double yaw = heading(plan[i], plan[i + 1]);
    plan[i].pose.orientation.x = 0.0;
    plan[i].pose.orientation.y = 0.0;
    plan[i].pose.orientation.z = std::sin(yaw / 2.0);
    plan[i].pose.orientation.w = std::cos(yaw / 2.0);
  }
  return true;
}

}  // namespace path_coverage
