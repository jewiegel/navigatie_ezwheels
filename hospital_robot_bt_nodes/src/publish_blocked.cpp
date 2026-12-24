// Copyright 2026 Improvia
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "hospital_robot_bt_nodes/publish_blocked.hpp"

#include <string>

namespace hospital_robot_bt_nodes
{

PublishBlocked::PublishBlocked(const std::string & name, const BT::NodeConfiguration & config)
: BT::DecoratorNode(name, config)
{
  auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  std::string topic = "navigation/blocked";
  getInput("topic", topic);
  publisher_ = node->create_publisher<std_msgs::msg::Bool>(
    topic, rclcpp::QoS(1).reliable().transient_local());
}

BT::NodeStatus PublishBlocked::tick()
{
  if (status() == BT::NodeStatus::IDLE) {
    publish(true);
  }
  setStatus(BT::NodeStatus::RUNNING);
  const BT::NodeStatus child_status = child_node_->executeTick();
  if (child_status != BT::NodeStatus::RUNNING) {
    publish(false);
  }
  return child_status;
}

void PublishBlocked::halt()
{
  if (status() == BT::NodeStatus::RUNNING) {
    publish(false);
  }
  BT::DecoratorNode::halt();
  setStatus(BT::NodeStatus::IDLE);   // the base class does not; tick() publishes true from IDLE
}

void PublishBlocked::publish(bool blocked)
{
  std_msgs::msg::Bool msg;
  msg.data = blocked;
  publisher_->publish(msg);
}

}  // namespace hospital_robot_bt_nodes

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<hospital_robot_bt_nodes::PublishBlocked>("PublishBlocked");
}
