#ifndef WAYPOINT_FOLLOW_WAYPOINT_FOLLOW_NODE_HPP
#define WAYPOINT_FOLLOW_WAYPOINT_FOLLOW_NODE_HPP

#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <ros/ros.h>

#include <string>
#include <vector>

struct Waypoint
{
  std::string name;
  double x;
  double y;
  double yaw;
};

class WaypointFollowNode
{
public:
  WaypointFollowNode();
  bool run();

private:
  bool loadWaypoints();
  move_base_msgs::MoveBaseGoal makeGoal(const Waypoint& waypoint) const;

  ros::NodeHandle private_nh_;
  std::string action_name_;
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> action_client_;
  std::string map_frame_;
  std::vector<Waypoint> waypoints_;
  double action_server_timeout_;
  double goal_timeout_;
  bool valid_configuration_;
};

#endif
