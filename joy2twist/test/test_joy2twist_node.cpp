// Copyright 2026 Husarion S.A.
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

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "joy2twist/joy2twist_node.hpp"

using joy2twist::Joy2TwistNode;
using joy2twist::MsgJoy;
using joy2twist::MsgTwist;

class TestJoy2TwistNode : public testing::Test
{
protected:
  // Parameters are "name:=value" strings
  std::shared_ptr<Joy2TwistNode> create_node(const std::vector<std::string> & params)
  {
    std::vector<const char *> args{"test", "--ros-args", "-r", "joy:=test_joy"};
    for (const auto & param : params) {
      args.push_back("-p");
      args.push_back(param.c_str());
    }
    rclcpp::init(static_cast<int>(args.size()), args.data());
    return std::make_shared<Joy2TwistNode>();
  }

  // Returns the node's output for a gamepad with every axis at the same value and every button
  // pressed
  MsgTwist twist_with_all_inputs_active(
    const std::vector<std::string> & params, float axis_value = 1.0f)
  {
    auto all_params = params;
    all_params.push_back("cmd_vel_topic:=test_cmd_vel");
    const auto node = create_node(all_params);

    MsgTwist::SharedPtr twist;
    const auto io_node = std::make_shared<rclcpp::Node>("test_io");
    const auto twist_sub = io_node->create_subscription<MsgTwist>(
      "test_cmd_vel", 1, [&](const MsgTwist::SharedPtr msg) { twist = msg; });
    const auto joy_pub = io_node->create_publisher<MsgJoy>("test_joy", rclcpp::SensorDataQoS());

    MsgJoy joy;
    joy.axes.assign(8, axis_value);
    joy.buttons.assign(11, 1);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(io_node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!twist && std::chrono::steady_clock::now() < deadline) {
      joy_pub->publish(joy);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!twist) {
      throw std::runtime_error("No twist received");
    }
    return *twist;
  }

  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(TestJoy2TwistNode, UnusedAxisIsZero)
{
  const auto twist = twist_with_all_inputs_active({"input_index_map.axis.linear_y:=''"});
  EXPECT_NE(0.0, twist.linear.x);
  EXPECT_EQ(0.0, twist.linear.y);
}

TEST_F(TestJoy2TwistNode, InputsOfOneAxisAreAdded)
{
  const auto twist = twist_with_all_inputs_active(
    {"input_index_map.axis.linear_x:='A1 B6 !B7 B8'", "linear_velocity_factor.regular:=1.0"});
  EXPECT_EQ(2.0, twist.linear.x);
}

// The value of a trigger's axis, and the expected input value. The axis reads 0 until the trigger
// moves for the first time.
class TestTrigger : public TestJoy2TwistNode,
                    public testing::WithParamInterface<std::pair<float, double>>
{
};

TEST_P(TestTrigger, IsActiveOnlyWhenPulled)
{
  const auto [axis_value, expected] = GetParam();
  const auto twist = twist_with_all_inputs_active(
    {"input_index_map.axis.linear_x:=T2", "input_index_map.axis.linear_y:='!T2'",
     "linear_velocity_factor.regular:=1.0"},
    axis_value);
  EXPECT_EQ(expected, twist.linear.x);
  EXPECT_EQ(-expected, twist.linear.y);
}

INSTANTIATE_TEST_SUITE_P(
  AxisValues, TestTrigger,
  testing::Values(std::pair(1.0f, 0.0), std::pair(0.0f, 0.0), std::pair(-1.0f, 1.0)));
