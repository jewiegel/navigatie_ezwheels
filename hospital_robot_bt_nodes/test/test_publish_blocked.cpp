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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "hospital_robot_bt_nodes/publish_blocked.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;

/// Returns whatever status the test sets.
class TestChild : public BT::ActionNodeBase
{
public:
  TestChild(
    const std::string & name, const BT::NodeConfiguration & config, const BT::NodeStatus & result)
  : BT::ActionNodeBase(name, config), result_(result) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override {return result_;}
  void halt() override {setStatus(BT::NodeStatus::IDLE);}

private:
  const BT::NodeStatus & result_;
};

class PublishBlockedTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("publish_blocked_test", "test_ns");
    factory_.registerNodeType<hospital_robot_bt_nodes::PublishBlocked>("PublishBlocked");
    factory_.registerBuilder(
      BT::CreateManifest<TestChild>("Child"),
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<TestChild>(name, config, child_status_);
      });
    blackboard_ = BT::Blackboard::create();
    blackboard_->set<rclcpp::Node::SharedPtr>("node", node_);
  }

  BT::Tree make_tree(const std::string & node_xml)
  {
    return factory_.createTreeFromText(
      "<root main_tree_to_execute=\"T\"><BehaviorTree ID=\"T\">" + node_xml +
      "</BehaviorTree></root>", blackboard_);
  }

  void listen(const std::string & topic)
  {
    sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      topic, rclcpp::QoS(10).reliable().transient_local(),
      [this](std_msgs::msg::Bool::SharedPtr msg) {received_.push_back(msg->data);});
  }

  // Spins until `count` messages arrived in total (or 3 s) and returns them all.
  std::vector<bool> wait_for(std::size_t count)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (received_.size() < count && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(10ms);
    }
    return received_;
  }

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  std::vector<bool> received_;
  BT::NodeStatus child_status_ = BT::NodeStatus::RUNNING;
  rclcpp::Node::SharedPtr node_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
};

TEST_F(PublishBlockedTest, TrueWhileChildRunsFalseWhenDone)
{
  listen("/test_ns/navigation/blocked");
  auto tree = make_tree("<PublishBlocked><Child/></PublishBlocked>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);   // no second true
  EXPECT_EQ(wait_for(1), std::vector<bool>({true}));
  child_status_ = BT::NodeStatus::SUCCESS;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(wait_for(2), std::vector<bool>({true, false}));
}

TEST_F(PublishBlockedTest, FalseWhenGoalIsCanceled)
{
  listen("/test_ns/other/blocked");
  auto tree = make_tree("<PublishBlocked topic=\"other/blocked\"><Child/></PublishBlocked>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(wait_for(1), std::vector<bool>({true}));
  tree.rootNode()->halt();   // what bt_navigator does on cancel
  EXPECT_EQ(wait_for(2), std::vector<bool>({true, false}));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);   // blocked again on the next goal
  EXPECT_EQ(wait_for(3), std::vector<bool>({true, false, true}));
}

TEST_F(PublishBlockedTest, ChildFailureIsPassedOn)
{
  listen("/test_ns/navigation/blocked");
  child_status_ = BT::NodeStatus::FAILURE;
  auto tree = make_tree("<PublishBlocked><Child/></PublishBlocked>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(wait_for(2).back());
}
