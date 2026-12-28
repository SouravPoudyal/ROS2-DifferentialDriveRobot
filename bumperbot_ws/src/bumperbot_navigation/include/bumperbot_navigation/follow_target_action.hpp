#ifndef BUMPERBOT_NAVIGATION__FOLLOW_TARGET_ACTION_HPP_
#define BUMPERBOT_NAVIGATION__FOLLOW_TARGET_ACTION_HPP_

#include <string>

#include "nav2_behavior_tree/bt_action_node.hpp"
#include "bumperbot_msgs/action/follow_target.hpp"

namespace bumperbot_navigation
{

class FollowTargetAction
  : public nav2_behavior_tree::BtActionNode<bumperbot_msgs::action::FollowTarget>
{
public:
  FollowTargetAction(
    const std::string & xml_tag_name,
    const std::string & action_name,
    const BT::NodeConfiguration & conf);

  void on_tick() override;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<std::string>("target_class", "chair", "Object class to track"),
        BT::InputPort<std::string>("target_id", "", "Optional fixed ByteTrack ID"),
        BT::InputPort<double>("standoff_dist", 1.5, "Target standoff distance (m)"),
        BT::InputPort<double>("timeout", 15.0, "Seconds without target before abort"),
        BT::InputPort<double>("hold_duration", 0.0, "0 = continuous; >0 = succeed after hold (s)"),
      });
  }
};

}  // namespace bumperbot_navigation

#endif  // BUMPERBOT_NAVIGATION__FOLLOW_TARGET_ACTION_HPP_