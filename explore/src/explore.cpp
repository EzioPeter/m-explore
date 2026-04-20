/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Jiri Horner nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#include <explore/explore.h>

#include <algorithm>
#include <cmath>
#include <thread>

#include <costmap_2d/cost_values.h>

inline static bool operator==(const geometry_msgs::Point& one,
                              const geometry_msgs::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

inline static double pointDistance(const geometry_msgs::Point& one,
                                   const geometry_msgs::Point& two)
{
  return std::hypot(one.x - two.x, one.y - two.y);
}

namespace explore
{
Explore::Explore()
  : private_nh_("~")
  , tf_listener_(ros::Duration(10.0))
  , costmap_client_(private_nh_, relative_nh_, &tf_listener_)
  , move_base_client_("move_base")
  , prev_distance_(0)
  , last_unknown_cells_(0)
  , have_map_progress_baseline_(false)
  , last_markers_count_(0)
  , goal_active_(false)
{
  double timeout;
  double map_progress_timeout;
  int map_progress_min_delta;
  double min_frontier_size;
  double travel_point_min_offset;
  double travel_point_max_offset;
  double travel_point_clearance;
  private_nh_.param("planner_frequency", planner_frequency_, 1.0);
  private_nh_.param("progress_timeout", timeout, 30.0);
  progress_timeout_ = ros::Duration(timeout);
  private_nh_.param("map_progress_timeout", map_progress_timeout, 24.0);
  map_progress_timeout_ = ros::Duration(map_progress_timeout);
  private_nh_.param("map_progress_min_delta", map_progress_min_delta, 30);
  map_progress_min_delta_ = std::max(1, map_progress_min_delta);
  private_nh_.param("visualize", visualize_, false);
  private_nh_.param("potential_scale", potential_scale_, 1e-3);
  private_nh_.param("orientation_scale", orientation_scale_, 0.0);
  private_nh_.param("gain_scale", gain_scale_, 1.0);
  private_nh_.param("min_frontier_size", min_frontier_size, 0.5);
  private_nh_.param("goal_blacklist_radius", goal_blacklist_radius_, 0.25);
  private_nh_.param("goal_aliasing_radius", goal_aliasing_radius_, 0.9);
  private_nh_.param("min_goal_distance", min_goal_distance_, 0.0);
  private_nh_.param("travel_point_min_offset", travel_point_min_offset, 0.45);
  private_nh_.param("travel_point_max_offset", travel_point_max_offset, 1.10);
  private_nh_.param("travel_point_clearance", travel_point_clearance, 0.25);
  private_nh_.param("external_pause_param", external_pause_param_,
                    std::string("/explore/suspend_until"));

  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
                                                 potential_scale_, gain_scale_,
                                                 min_frontier_size,
                                                 travel_point_min_offset,
                                                 travel_point_max_offset,
                                                 travel_point_clearance);

  if (visualize_) {
    marker_array_publisher_ =
        private_nh_.advertise<visualization_msgs::MarkerArray>("frontiers", 10);
  }

  ROS_INFO("Waiting to connect to move_base server");
  move_base_client_.waitForServer();
  ROS_INFO("Connected to move_base server");

  exploring_timer_ =
      relative_nh_.createTimer(ros::Duration(1. / planner_frequency_),
                               [this](const ros::TimerEvent&) { makePlan(); });
}

Explore::~Explore()
{
  stop();
}

void Explore::visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers)
{
  std_msgs::ColorRGBA blue;
  blue.r = 0;
  blue.g = 0;
  blue.b = 1.0;
  blue.a = 1.0;
  std_msgs::ColorRGBA red;
  red.r = 1.0;
  red.g = 0;
  red.b = 0;
  red.a = 1.0;
  std_msgs::ColorRGBA green;
  green.r = 0;
  green.g = 1.0;
  green.b = 0;
  green.a = 1.0;

  ROS_DEBUG("visualising %lu frontiers", frontiers.size());
  visualization_msgs::MarkerArray markers_msg;
  std::vector<visualization_msgs::Marker>& markers = markers_msg.markers;
  visualization_msgs::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = ros::Time::now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  m.lifetime = ros::Duration(0);
  m.frame_locked = true;

  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::Marker::POINTS;
    m.id = int(id);
    m.pose.position = {};
    m.scale.x = 0.18;
    m.scale.y = 0.18;
    m.scale.z = 0.18;
    m.points = frontier.points;
    if (goalOnBlacklist(frontier.travel_point)) {
      m.color = red;
    } else {
      m.color = blue;
    }
    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.travel_point;
    double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;
    markers.push_back(m);
    ++id;
  }
  size_t current_markers_count = markers.size();

  m.action = visualization_msgs::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_.publish(markers_msg);
}

void Explore::makePlan()
{
  const ros::Time now = ros::Time::now();
  double suspend_until = 0.0;
  if (ros::param::get(external_pause_param_, suspend_until) &&
      suspend_until > 0.0 && now < ros::Time(suspend_until)) {
    ROS_WARN_THROTTLE(
        2.0,
        "Exploration planning is temporarily paused by external recovery for "
        "%.1fs",
        (ros::Time(suspend_until) - now).toSec());
    return;
  }

  auto pose = costmap_client_.getRobotPose();
  auto frontiers = search_.searchFrom(pose.position);
  ROS_DEBUG("found %lu frontiers", frontiers.size());
  for (size_t i = 0; i < frontiers.size(); ++i) {
    ROS_DEBUG("frontier %zd cost: %f", i, frontiers[i].cost);
  }

  if (frontiers.empty()) {
    ROS_WARN_THROTTLE(5.0,
                      "No frontier candidates found; keeping exploration alive "
                      "and waiting for fallback motion or new map data.");
    if (visualize_) {
      visualizeFrontiers(frontiers);
    }
    return;
  }

  if (visualize_) {
    visualizeFrontiers(frontiers);
  }

  const bool map_stalled = mapProgressStalled(now);

  auto frontier = std::find_if(frontiers.begin(), frontiers.end(),
                               [this](const frontier_exploration::Frontier& f) {
                                 return !goalOnBlacklist(f.travel_point) &&
                                        f.min_distance >= min_goal_distance_;
                               });
  bool forced_goal = false;
  if (frontier == frontiers.end()) {
    ROS_WARN_THROTTLE(5.0,
                      "All frontier candidates were filtered or blacklisted; "
                      "clearing blacklist and reusing the best available target.");
    frontier_blacklist_.clear();
    frontier = std::find_if(frontiers.begin(), frontiers.end(),
                            [this](const frontier_exploration::Frontier& f) {
                              return f.min_distance >= min_goal_distance_;
                            });
    if (frontier == frontiers.end()) {
      frontier = frontiers.begin();
    }
    forced_goal = true;
  }
  geometry_msgs::Point target_position = frontier->travel_point;

  if (goal_active_ && !map_stalled) {
    auto active_frontier = std::find_if(
        frontiers.begin(), frontiers.end(),
        [this](const frontier_exploration::Frontier& f) {
          return !goalOnBlacklist(f.travel_point) &&
                 f.min_distance >= min_goal_distance_ &&
                 pointDistance(f.travel_point, prev_goal_) <=
                     goal_aliasing_radius_;
        });
    if (active_frontier != frontiers.end()) {
      frontier = active_frontier;
      target_position = frontier->travel_point;
      forced_goal = false;
    }
  }

  if (map_stalled && goal_active_) {
    frontier_blacklist_.push_back(prev_goal_);
    goal_active_ = false;
    move_base_client_.cancelAllGoals();
    last_map_progress_ = now;
    ROS_WARN("Map has not expanded for %.1fs; blacklisting the current target "
             "and selecting a different frontier.",
             map_progress_timeout_.toSec());
    makePlan();
    return;
  }

  bool same_goal =
      goal_active_ && !forced_goal &&
      pointDistance(prev_goal_, target_position) <= goal_aliasing_radius_;
  if (!same_goal) {
    prev_goal_ = target_position;
  }
  if (!same_goal || prev_distance_ > frontier->min_distance) {
    last_progress_ = ros::Time::now();
    prev_distance_ = frontier->min_distance;
  }
  if (ros::Time::now() - last_progress_ > progress_timeout_) {
    frontier_blacklist_.push_back(target_position);
    goal_active_ = false;
    move_base_client_.cancelAllGoals();
    ROS_DEBUG("Adding current goal to black list");
    makePlan();
    return;
  }

  if (same_goal) {
    return;
  }

  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.pose.position = target_position;
  goal.target_pose.pose.orientation.w = 1.;
  goal.target_pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.target_pose.header.stamp = ros::Time::now();
  move_base_client_.sendGoal(
      goal, [this, target_position](
                const actionlib::SimpleClientGoalState& status,
                const move_base_msgs::MoveBaseResultConstPtr& result) {
        reachedGoal(status, result, target_position);
      });
  goal_active_ = true;
}

unsigned int Explore::countUnknownCells()
{
  auto* costmap = costmap_client_.getCostmap();
  std::lock_guard<costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  const unsigned char* map = costmap->getCharMap();
  const unsigned int size =
      costmap->getSizeInCellsX() * costmap->getSizeInCellsY();

  unsigned int unknown_count = 0;
  for (unsigned int i = 0; i < size; ++i) {
    if (map[i] == costmap_2d::NO_INFORMATION) {
      ++unknown_count;
    }
  }
  return unknown_count;
}

bool Explore::mapProgressStalled(const ros::Time& now)
{
  const unsigned int unknown_count = countUnknownCells();

  if (!have_map_progress_baseline_) {
    have_map_progress_baseline_ = true;
    last_unknown_cells_ = unknown_count;
    last_map_progress_ = now;
    return false;
  }

  if (unknown_count + map_progress_min_delta_ < last_unknown_cells_) {
    last_unknown_cells_ = unknown_count;
    last_map_progress_ = now;
    ROS_DEBUG("Map progress detected, unknown cells now %u", unknown_count);
    return false;
  }

  if (unknown_count > last_unknown_cells_ + map_progress_min_delta_) {
    last_unknown_cells_ = unknown_count;
    last_map_progress_ = now;
    return false;
  }

  return now - last_map_progress_ > map_progress_timeout_;
}

bool Explore::goalOnBlacklist(const geometry_msgs::Point& goal)
{
  for (auto& frontier_goal : frontier_blacklist_) {
    double x_diff = fabs(goal.x - frontier_goal.x);
    double y_diff = fabs(goal.y - frontier_goal.y);

    if (x_diff < goal_blacklist_radius_ && y_diff < goal_blacklist_radius_)
      return true;
  }
  return false;
}

void Explore::reachedGoal(const actionlib::SimpleClientGoalState& status,
                          const move_base_msgs::MoveBaseResultConstPtr&,
                          const geometry_msgs::Point& frontier_goal)
{
  ROS_DEBUG("Reached goal with status: %s", status.toString().c_str());
  goal_active_ = false;
  if (status == actionlib::SimpleClientGoalState::ABORTED) {
    frontier_blacklist_.push_back(frontier_goal);
    ROS_DEBUG("Adding current goal to black list");
  }

  oneshot_ = relative_nh_.createTimer(
      ros::Duration(0, 0), [this](const ros::TimerEvent&) { makePlan(); },
      true);
}

void Explore::start()
{
  exploring_timer_.start();
}

void Explore::stop()
{
  goal_active_ = false;
  move_base_client_.cancelAllGoals();
  exploring_timer_.stop();
  ROS_INFO("Exploration stopped.");
}

}  // namespace explore

int main(int argc, char** argv)
{
  ros::init(argc, argv, "explore");
  if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                     ros::console::levels::Debug)) {
    ros::console::notifyLoggerLevelsChanged();
  }
  explore::Explore explore;
  ros::spin();

  return 0;
}
