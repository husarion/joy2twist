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

  // Returns the node's output for a gamepad with every axis at 1 and every button pressed
  MsgTwist twist_with_all_inputs_active(const std::vector<std::string> & params)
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
    joy.axes.assign(8, 1.0f);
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

TEST_F(TestJoy2TwistNode, UnusedFastModeIsNotPressed)
{
  const auto twist = twist_with_all_inputs_active(
    {"input_index_map.fast_mode:=''", "linear_velocity_factor.slow:=0.25"});
  EXPECT_EQ(0.25, twist.linear.x);
}

TEST_F(TestJoy2TwistNode, UnusedSlowModeIsNotPressed)
{
  const auto twist = twist_with_all_inputs_active(
    {"input_index_map.slow_mode:=''", "linear_velocity_factor.fast:=2.0"});
  EXPECT_EQ(2.0, twist.linear.x);
}

TEST_F(TestJoy2TwistNode, ExtraOutputStopsWithMainOutput)
{
  const auto node = create_node(
    {"cmd_vel_topic:=test_cmd_vel", "extra_outputs:=[arm]", "arm.cmd_vel_topic:=test_arm",
     "arm.input_index_map.axis.linear_x:=A4", "arm.linear_velocity_factor.regular:=0.25"});

  MsgTwist main;
  MsgTwist arm;
  const auto io_node = std::make_shared<rclcpp::Node>("test_io");
  const auto main_sub = io_node->create_subscription<MsgTwist>(
    "test_cmd_vel", 1, [&](const MsgTwist::SharedPtr msg) { main = *msg; });
  const auto arm_sub = io_node->create_subscription<MsgTwist>(
    "test_arm", 1, [&](const MsgTwist::SharedPtr msg) { arm = *msg; });
  const auto joy_pub = io_node->create_publisher<MsgJoy>("test_joy", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(io_node);

  MsgJoy joy;
  joy.axes.assign(8, 1.0f);
  const auto publish_until = [&](const auto & done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      joy_pub->publish(joy);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };

  joy.buttons.assign(11, 1);
  publish_until([&] { return main.linear.x != 0.0 && arm.linear.x != 0.0; });
  EXPECT_EQ(0.5, main.linear.x);
  EXPECT_EQ(0.25, arm.linear.x);
  EXPECT_EQ(0.0, arm.linear.y);  // not set, so unused

  joy.buttons.assign(11, 0);
  publish_until([&] { return main.linear.x == 0.0 && arm.linear.x == 0.0; });
  EXPECT_EQ(0.0, main.linear.x);
  EXPECT_EQ(0.0, arm.linear.x);
}

// The node must not start without a way to stop the robot
class TestRequiredInput : public TestJoy2TwistNode, public testing::WithParamInterface<const char *>
{
};

TEST_P(TestRequiredInput, EmptyMappingThrows)
{
  EXPECT_THROW(
    create_node({std::string("input_index_map.") + GetParam() + ":=''"}), std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(
  Inputs, TestRequiredInput,
  testing::Values("dead_man_switch", "e_stop_trigger", "e_stop_reset", "enable_e_stop_reset"));
