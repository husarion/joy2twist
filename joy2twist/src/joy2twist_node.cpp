#include "joy2twist/joy2twist_node.hpp"

namespace joy2twist
{
using std::placeholders::_1;

Joy2TwistNode::Joy2TwistNode() : Node("joy2twist_node")
{
  using namespace std::placeholders;

  declare_parameters();
  load_parameters();

  joy_sub_ = create_subscription<MsgJoy>(
    "joy", rclcpp::SensorDataQoS(), std::bind(&Joy2TwistNode::joy_cb, this, _1));

  outputs_.push_back(create_output("", "cmd_vel"));
  const auto extra_outputs = this->get_parameter("extra_outputs").as_string_array();
  for (const auto & name : extra_outputs) {
    outputs_.push_back(create_output(name + ".", name));
  }

  if (e_stop_present_) {
    e_stop_sub_ = this->create_subscription<MsgBool>(
      e_stop_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      std::bind(&Joy2TwistNode::e_stop_cb, this, _1));
    e_stop_reset_client_ = this->create_client<SrvTrigger>(e_stop_reset_srv_);
    e_stop_trigger_client_ = this->create_client<SrvTrigger>(e_stop_trigger_srv_);
  }

  diagnostic_updater_ = std::make_shared<diagnostic_updater::Updater>(this);
  diagnostic_updater_->setHardwareID("Joy2Twist");
  diagnostic_updater_->add(
    "Joy2Twist Diagnostics", [this](diagnostic_updater::DiagnosticStatusWrapper & status) {
      if (diagnostic_status_ == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Joy2Twist is running");
      } else {
        status.summary(
          diagnostic_msgs::msg::DiagnosticStatus::WARN,
          "Unexpected number of buttons or axes in joy message, you might not be using a X-Input "
          "compatible gamepad.");
      }
    });

  RCLCPP_INFO(get_logger(), "Initialized node!");
}

void Joy2TwistNode::declare_parameters()
{
  this->declare_parameter<bool>("cmd_vel_stamped", false);
  this->declare_parameter<std::vector<std::string>>("extra_outputs", std::vector<std::string>{});

  this->declare_parameter<bool>("e_stop.present", false);
  this->declare_parameter<std::string>("e_stop.topic", "e_stop");
  this->declare_parameter<std::string>("e_stop.reset_srv", "e_stop_reset");
  this->declare_parameter<std::string>("e_stop.trigger_srv", "e_stop_trigger");

  this->declare_parameter<std::string>("input_index_map.dead_man_switch", "B4");
  this->declare_parameter<std::string>("input_index_map.fast_mode", "B7");
  this->declare_parameter<std::string>("input_index_map.slow_mode", "B5");
  this->declare_parameter<std::string>("input_index_map.e_stop_reset", "B1");
  this->declare_parameter<std::string>("input_index_map.e_stop_trigger", "B2");
  this->declare_parameter<std::string>("input_index_map.enable_e_stop_reset", "B6");
}

void Joy2TwistNode::load_parameters()
{
  this->get_parameter<bool>("cmd_vel_stamped", cmd_vel_stamped_);

  this->get_parameter<bool>("e_stop.present", e_stop_present_);
  this->get_parameter<std::string>("e_stop.topic", e_stop_topic_);
  this->get_parameter<std::string>("e_stop.reset_srv", e_stop_reset_srv_);
  this->get_parameter<std::string>("e_stop.trigger_srv", e_stop_trigger_srv_);

  RawInputIndex raw_input_index{};

  this->get_parameter<std::string>(
    "input_index_map.dead_man_switch", raw_input_index.dead_man_switch);
  this->get_parameter<std::string>("input_index_map.fast_mode", raw_input_index.fast_mode);
  this->get_parameter<std::string>("input_index_map.slow_mode", raw_input_index.slow_mode);
  this->get_parameter<std::string>("input_index_map.e_stop_reset", raw_input_index.e_stop_reset);
  this->get_parameter<std::string>(
    "input_index_map.e_stop_trigger", raw_input_index.e_stop_trigger);
  this->get_parameter<std::string>(
    "input_index_map.enable_e_stop_reset", raw_input_index.enable_e_stop_reset);

  parse_joy_inputs(raw_input_index);
}

void Joy2TwistNode::parse_joy_inputs(const RawInputIndex & raw_input_index)
{
  input_index_.dead_man_switch = JoyInput::from_string(raw_input_index.dead_man_switch);
  input_index_.fast_mode = JoyInput::optional_from_string(raw_input_index.fast_mode);
  input_index_.slow_mode = JoyInput::optional_from_string(raw_input_index.slow_mode);
  input_index_.e_stop_reset = JoyInput::from_string(raw_input_index.e_stop_reset);
  input_index_.e_stop_trigger = JoyInput::from_string(raw_input_index.e_stop_trigger);
  input_index_.enable_e_stop_reset = JoyInput::from_string(raw_input_index.enable_e_stop_reset);
}

TwistOutput Joy2TwistNode::create_output(
  const std::string & prefix, const std::string & default_topic)
{
  // Only the main output, which has no prefix, has default axes
  const auto declare_axis = [&](const std::string & name, const std::string & default_input) {
    return JoyInput::optional_from_string(this->declare_parameter<std::string>(
      prefix + "input_index_map.axis." + name, prefix.empty() ? default_input : ""));
  };
  const auto declare_factors = [&](const std::string & name) {
    return std::map<std::string, float>{
      {kFast, this->declare_parameter<float>(prefix + name + ".fast", 1.0)},
      {kRegular, this->declare_parameter<float>(prefix + name + ".regular", 0.5)},
      {kSlow, this->declare_parameter<float>(prefix + name + ".slow", 0.2)}};
  };

  TwistOutput output;
  output.angular_z = declare_axis("angular_z", "A2");
  output.linear_x = declare_axis("linear_x", "A1");
  output.linear_y = declare_axis("linear_y", "A0");
  output.linear_velocity_factors = declare_factors("linear_velocity_factor");
  output.angular_velocity_factors = declare_factors("angular_velocity_factor");

  const auto topic = this->declare_parameter<std::string>(prefix + "cmd_vel_topic", default_topic);
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().reliable();
  if (cmd_vel_stamped_) {
    output.twist_stamped_pub = create_publisher<MsgTwistStamped>(topic, qos);
  } else {
    output.twist_pub = create_publisher<MsgTwist>(topic, qos);
  }
  return output;
}

float Joy2TwistNode::get_joy_input(
  const MsgJoy::SharedPtr joy_msg, const JoyInput & joy_input) const
{
  if (joy_input.type == JoyInput::Type::UNUSED) {
    return 0.0f;
  }

  float negation_factor = joy_input.is_inverted ? -1.0f : 1.0f;

  if (joy_input.type == JoyInput::Type::AXIS) {
    return joy_msg->axes.at(joy_input.index) * negation_factor;
  }

  if (joy_input.type == JoyInput::Type::BUTTON) {
    return static_cast<float>(joy_msg->buttons.at(joy_input.index)) * negation_factor;
  }

  throw std::invalid_argument("Invalid JoyInput type");
}

bool Joy2TwistNode::get_joy_input_as_btn(
  const MsgJoy::SharedPtr joy_msg, const JoyInput & joy_input) const
{
  if (joy_input.type == JoyInput::Type::UNUSED) {
    return false;
  }

  if (joy_input.type == JoyInput::Type::AXIS) {
    auto axis = joy_msg->axes.at(joy_input.index);

    if (joy_input.is_inverted) {
      return axis < -kAxisToButtonDeadzone ? 1 : 0;
    }
    return axis > kAxisToButtonDeadzone ? 1 : 0;
  }

  if (joy_input.type == JoyInput::Type::BUTTON) {
    auto value = static_cast<bool>(joy_msg->buttons.at(joy_input.index));
    return joy_input.is_inverted ? !value : value;
  }

  throw std::invalid_argument("Invalid JoyInput type");
}

void Joy2TwistNode::e_stop_cb(const MsgBool::SharedPtr bool_msg) { e_stop_state_ = bool_msg->data; }

void Joy2TwistNode::joy_cb(const MsgJoy::SharedPtr joy_msg)
{
  handle_x_input_check(joy_msg);
  handle_e_stop(joy_msg);

  if (get_joy_input_as_btn(joy_msg, input_index_.dead_man_switch)) {
    driving_mode_ = true;
    for (const auto & output : outputs_) {
      MsgTwist twist_msg;
      convert_joy_to_twist(joy_msg, output, twist_msg);
      publish_twist(output, twist_msg);
    }
  } else if (driving_mode_) {
    driving_mode_ = false;
    publish_stop();
  }
}

void Joy2TwistNode::convert_joy_to_twist(
  const MsgJoy::SharedPtr joy_msg, const TwistOutput & output, MsgTwist & twist_msg)
{
  float linear_velocity_factor{}, angular_velocity_factor{};
  std::tie(linear_velocity_factor, angular_velocity_factor) = determine_velocity_factor(
    joy_msg, output);

  twist_msg.angular.z = angular_velocity_factor * get_joy_input(joy_msg, output.angular_z);
  twist_msg.linear.x = linear_velocity_factor * get_joy_input(joy_msg, output.linear_x);
  twist_msg.linear.y = linear_velocity_factor * get_joy_input(joy_msg, output.linear_y);
}

std::pair<float, float> Joy2TwistNode::determine_velocity_factor(
  const MsgJoy::SharedPtr joy_msg, const TwistOutput & output)
{
  float linear_velocity_factor = output.linear_velocity_factors.at(kRegular);
  float angular_velocity_factor = output.angular_velocity_factors.at(kRegular);
  if (
    get_joy_input_as_btn(joy_msg, input_index_.slow_mode) &&
    !get_joy_input_as_btn(joy_msg, input_index_.fast_mode)) {
    linear_velocity_factor = output.linear_velocity_factors.at(kSlow);
    angular_velocity_factor = output.angular_velocity_factors.at(kSlow);
  } else if (
    get_joy_input_as_btn(joy_msg, input_index_.fast_mode) &&
    !get_joy_input_as_btn(joy_msg, input_index_.slow_mode)) {
    linear_velocity_factor = output.linear_velocity_factors.at(kFast);
    angular_velocity_factor = output.angular_velocity_factors.at(kFast);
  }
  return std::make_pair(linear_velocity_factor, angular_velocity_factor);
}

void Joy2TwistNode::publish_twist(const TwistOutput & output, const MsgTwist & twist_msg)
{
  if (cmd_vel_stamped_) {
    MsgTwistStamped twist_stamped_msg;
    twist_stamped_msg.header.stamp = this->get_clock()->now();
    twist_stamped_msg.twist = twist_msg;
    output.twist_stamped_pub->publish(twist_stamped_msg);
  } else {
    output.twist_pub->publish(twist_msg);
  }
}

void Joy2TwistNode::publish_stop()
{
  for (const auto & output : outputs_) {
    publish_twist(output, MsgTwist());
  }
}

void Joy2TwistNode::call_trigger_service(const rclcpp::Client<SrvTrigger>::SharedPtr & client) const
{
  if (!client->wait_for_service(std::chrono::milliseconds(2000))) {
    RCLCPP_ERROR(this->get_logger(), "Can't contact %s service", client->get_service_name());
    return;
  }

  const auto request = std::make_shared<SrvTrigger::Request>();

  client->async_send_request(request, [&](const rclcpp::Client<SrvTrigger>::SharedFuture future) {
    trigger_service_cb(future, client->get_service_name());
  });
}

void Joy2TwistNode::trigger_service_cb(
  const rclcpp::Client<SrvTrigger>::SharedFuture & future, const std::string & service_name) const
{
  if (!future.get()->success) {
    RCLCPP_ERROR(
      this->get_logger(), "Failed to call %s service: %s", service_name.c_str(),
      future.get()->message.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Successfully called %s service", service_name.c_str());
}

void Joy2TwistNode::handle_e_stop(const std::shared_ptr<MsgJoy> joy_msg)
{
  if (!e_stop_present_) {
    return;
  }

  if (get_joy_input_as_btn(joy_msg, input_index_.e_stop_trigger)) {
    if (!e_stop_state_) {
      // Stop the robot before trying to call the e-stop trigger service
      publish_stop();
      call_trigger_service(e_stop_trigger_client_);
    }
    return;
  }

  if (
    get_joy_input_as_btn(joy_msg, input_index_.enable_e_stop_reset) &&
    get_joy_input_as_btn(joy_msg, input_index_.e_stop_reset) && e_stop_state_) {
    call_trigger_service(e_stop_reset_client_);
  }
}

void Joy2TwistNode::handle_x_input_check(const std::shared_ptr<MsgJoy> joy_msg)
{
  if (joy_msg->buttons.size() != 11 || joy_msg->axes.size() != 8) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Unexpected number of buttons or axes in joy message, you might not be using a X-Input "
      "compatible gamepad.");
    diagnostic_status_ = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  } else {
    diagnostic_status_ = diagnostic_msgs::msg::DiagnosticStatus::OK;
  }
}

}  // namespace joy2twist
