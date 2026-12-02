#include "waypoint_follow_node.hpp"

#include <XmlRpcValue.h>

#include <csignal>
#include <cmath>
#include <cstdlib>

namespace
{
volatile std::sig_atomic_t g_stop_requested = 0;

void stopHandler(int)
{
  g_stop_requested = 1;
}

std::string loadActionName(ros::NodeHandle& private_nh)
{
  std::string action_name;
  private_nh.param<std::string>("move_base_action", action_name, "move_base");
  return action_name;
}

bool readNumber(XmlRpc::XmlRpcValue& value, double& number)
{
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
  {
    number = static_cast<int>(value);
  }
  else if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
  {
    number = static_cast<double>(value);
  }
  else
  {
    return false;
  }
  return std::isfinite(number);
}
}  // namespace

WaypointFollowNode::WaypointFollowNode()
  : private_nh_("~")
  , action_name_(loadActionName(private_nh_))
  , action_client_(action_name_, true)
  , action_server_timeout_(10.0)
  , goal_timeout_(0.0)
  , valid_configuration_(true)
{
  private_nh_.param<std::string>("map_frame", map_frame_, "map");
  private_nh_.param("action_server_timeout", action_server_timeout_, 10.0);
  private_nh_.param("goal_timeout", goal_timeout_, 0.0);

  if (action_name_.empty() || map_frame_.empty() ||
      !std::isfinite(action_server_timeout_) ||
      !std::isfinite(goal_timeout_) ||
      action_server_timeout_ <= 0.0 || goal_timeout_ < 0.0)
  {
    ROS_ERROR("move_base_action/map_frame must be non-empty, "
              "action_server_timeout positive, and goal_timeout non-negative");
    valid_configuration_ = false;
    return;
  }

  valid_configuration_ = loadWaypoints();
}

bool WaypointFollowNode::loadWaypoints()
{
  XmlRpc::XmlRpcValue waypoint_config;
  if (!private_nh_.getParam("waypoints", waypoint_config) ||
      waypoint_config.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      waypoint_config.size() == 0)
  {
    ROS_ERROR("~waypoints must be a non-empty list of {name, x, y, yaw} entries");
    return false;
  }

  for (int i = 0; i < waypoint_config.size(); ++i)
  {
    XmlRpc::XmlRpcValue& entry = waypoint_config[i];
    if (entry.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
        !entry.hasMember("name") || !entry.hasMember("x") ||
        !entry.hasMember("y") || !entry.hasMember("yaw") ||
        entry["name"].getType() != XmlRpc::XmlRpcValue::TypeString)
    {
      ROS_ERROR("Waypoint %d must contain a string name and numeric x, y, yaw", i);
      return false;
    }

    Waypoint waypoint;
    waypoint.name = static_cast<std::string>(entry["name"]);
    if (waypoint.name.empty() ||
        !readNumber(entry["x"], waypoint.x) ||
        !readNumber(entry["y"], waypoint.y) ||
        !readNumber(entry["yaw"], waypoint.yaw))
    {
      ROS_ERROR("Waypoint %d has an empty name or invalid/non-finite coordinates", i);
      return false;
    }
    waypoints_.push_back(waypoint);
  }

  ROS_INFO("Loaded %zu waypoints in frame '%s'", waypoints_.size(), map_frame_.c_str());
  return true;
}

move_base_msgs::MoveBaseGoal WaypointFollowNode::makeGoal(const Waypoint& waypoint) const
{
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = map_frame_;
  goal.target_pose.header.stamp = ros::Time::now();
  goal.target_pose.pose.position.x = waypoint.x;
  goal.target_pose.pose.position.y = waypoint.y;
  goal.target_pose.pose.orientation.z = std::sin(waypoint.yaw * 0.5);
  goal.target_pose.pose.orientation.w = std::cos(waypoint.yaw * 0.5);
  return goal;
}

bool WaypointFollowNode::run()
{
  if (!valid_configuration_)
  {
    return false;
  }

  ROS_INFO("Waiting for move_base action server '%s'...", action_name_.c_str());
  if (!action_client_.waitForServer(ros::Duration(action_server_timeout_)))
  {
    ROS_ERROR("Timed out waiting for action server '%s'", action_name_.c_str());
    return false;
  }

  for (std::size_t i = 0; i < waypoints_.size() && ros::ok() && !g_stop_requested; ++i)
  {
    const Waypoint& waypoint = waypoints_[i];
    ROS_INFO("Sending waypoint %zu/%zu: '%s' (x=%.3f, y=%.3f, yaw=%.3f)",
             i + 1, waypoints_.size(), waypoint.name.c_str(),
             waypoint.x, waypoint.y, waypoint.yaw);
    action_client_.sendGoal(makeGoal(waypoint));

    // Poll so a SIGINT/SIGTERM can cancel the active goal before shutdown.
    const ros::WallTime start = ros::WallTime::now();
    bool completed = false;
    bool timed_out = false;
    while (!completed && !g_stop_requested)
    {
      completed = action_client_.waitForResult(ros::Duration(0.1));
      if (!completed && goal_timeout_ > 0.0 &&
          (ros::WallTime::now() - start).toSec() > goal_timeout_)
      {
        timed_out = true;
        break;
      }
    }

    if (g_stop_requested)
    {
      ROS_WARN("Stop requested: cancelling waypoint '%s'", waypoint.name.c_str());
      action_client_.cancelGoal();
      action_client_.waitForResult(ros::Duration(2.0));
      return false;
    }

    if (timed_out)
    {
      action_client_.cancelGoal();
      action_client_.waitForResult(ros::Duration(2.0));
      ROS_ERROR("Timed out waiting for waypoint '%s'", waypoint.name.c_str());
      return false;
    }

    if (action_client_.getState() != actionlib::SimpleClientGoalState::SUCCEEDED)
    {
      ROS_ERROR("Waypoint '%s' failed: %s",
                waypoint.name.c_str(), action_client_.getState().toString().c_str());
      return false;
    }
    ROS_INFO("Reached waypoint '%s'", waypoint.name.c_str());
  }

  if (ros::ok() && !g_stop_requested)
  {
    ROS_INFO("All waypoints reached");
    return true;
  }
  return false;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "waypoint_follow", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, stopHandler);
  std::signal(SIGTERM, stopHandler);
  WaypointFollowNode node;
  return node.run() ? EXIT_SUCCESS : EXIT_FAILURE;
}
