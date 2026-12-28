#include "bumperbot_navigation/follow_target_action.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"

namespace bumperbot_navigation
{

FollowTargetAction::FollowTargetAction(
  const std::string & xml_tag_name,
  const std::string & action_name,
  const BT::NodeConfiguration & conf)
: BtActionNode<bumperbot_msgs::action::FollowTarget>(xml_tag_name, action_name, conf)
{
}

void FollowTargetAction::on_tick()
{
  std::string target_class = "chair";
  std::string target_id = "";
  double standoff_dist = 1.5;
  double timeout = 15.0;
  double hold_duration = 0.0;

  getInput("target_class", target_class);
  getInput("target_id", target_id);
  getInput("standoff_dist", standoff_dist);
  getInput("timeout", timeout);
  getInput("hold_duration", hold_duration);

  goal_.target_class = target_class;
  goal_.target_id = target_id;
  goal_.standoff_dist = static_cast<float>(standoff_dist);
  goal_.timeout = static_cast<float>(timeout);
  goal_.hold_duration = static_cast<float>(hold_duration);
}

}  // namespace bumperbot_navigation

BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<bumperbot_navigation::FollowTargetAction>(
        name, "follow_target", config);
    };

  factory.registerBuilder<bumperbot_navigation::FollowTargetAction>(
    "FollowTarget", builder);
}