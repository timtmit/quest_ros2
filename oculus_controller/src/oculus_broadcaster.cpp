#include "oculus_controller/oculus_broadcaster.hpp"

#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace oculus_broadcaster
{

namespace
{
const std::vector<std::string> kVelocityInterfaces = {
  "velocity.linear.x", "velocity.linear.y", "velocity.linear.z",
  "velocity.angular.x", "velocity.angular.y", "velocity.angular.z"};
}  // namespace

controller_interface::CallbackReturn OculusBroadcaster::on_init()
{
  try
  {
    left_pose_pub_ =
      get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
        "~/left/pose",
        rclcpp::SensorDataQoS());

    right_pose_pub_ =
      get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
        "~/right/pose",
        rclcpp::SensorDataQoS());

    left_twist_pub_ =
      get_node()->create_publisher<geometry_msgs::msg::TwistStamped>(
        "~/left/twist",
        rclcpp::SensorDataQoS());

    right_twist_pub_ =
      get_node()->create_publisher<geometry_msgs::msg::TwistStamped>(
        "~/right/twist",
        rclcpp::SensorDataQoS());

    left_joy_pub_ =
      get_node()->create_publisher<sensor_msgs::msg::Joy>(
        "~/left/joy",
        rclcpp::SensorDataQoS());

    right_joy_pub_ =
      get_node()->create_publisher<sensor_msgs::msg::Joy>(
        "~/right/joy",
        rclcpp::SensorDataQoS());
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Failed to create publishers: %s",
      e.what());

    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn OculusBroadcaster::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Configuring OculusBroadcaster");

  return controller_interface::CallbackReturn::SUCCESS;
}


controller_interface::InterfaceConfiguration
OculusBroadcaster::command_interface_configuration() const
{
  // This is a read-only broadcaster.
  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::NONE,
    {}
  };
}


controller_interface::InterfaceConfiguration
OculusBroadcaster::state_interface_configuration() const
{
  std::vector<std::string> interfaces;

  interfaces.push_back("quest_sample/seq");
  interfaces.push_back("quest_sample/stamp");

  interfaces.push_back("quest_left/position.x");
  interfaces.push_back("quest_left/position.y");
  interfaces.push_back("quest_left/position.z");

  interfaces.push_back("quest_left/orientation.x");
  interfaces.push_back("quest_left/orientation.y");
  interfaces.push_back("quest_left/orientation.z");
  interfaces.push_back("quest_left/orientation.w");

  interfaces.push_back("quest_left/joystick.x");
  interfaces.push_back("quest_left/joystick.y");

  interfaces.push_back("quest_left/trigger");
  interfaces.push_back("quest_left/grip");

  interfaces.push_back("quest_left/button.x");
  interfaces.push_back("quest_left/button.y");
  interfaces.push_back("quest_left/button.joystick");
  interfaces.push_back("quest_left/button.trigger");
  interfaces.push_back("quest_left/button.grip");
  interfaces.push_back("quest_left/button.thumb_up");
  interfaces.push_back("quest_left/position_tracked");
  for (const auto & name : kVelocityInterfaces) interfaces.push_back("quest_left/" + name);
  interfaces.push_back("quest_left/velocity_valid");

  interfaces.push_back("quest_right/position.x");
  interfaces.push_back("quest_right/position.y");
  interfaces.push_back("quest_right/position.z");

  interfaces.push_back("quest_right/orientation.x");
  interfaces.push_back("quest_right/orientation.y");
  interfaces.push_back("quest_right/orientation.z");
  interfaces.push_back("quest_right/orientation.w");

  interfaces.push_back("quest_right/joystick.x");
  interfaces.push_back("quest_right/joystick.y");

  interfaces.push_back("quest_right/trigger");
  interfaces.push_back("quest_right/grip");

  interfaces.push_back("quest_right/button.a");
  interfaces.push_back("quest_right/button.b");
  interfaces.push_back("quest_right/button.joystick");
  interfaces.push_back("quest_right/button.trigger");
  interfaces.push_back("quest_right/button.grip");
  interfaces.push_back("quest_right/button.thumb_up");
  interfaces.push_back("quest_right/position_tracked");
  for (const auto & name : kVelocityInterfaces) interfaces.push_back("quest_right/" + name);
  interfaces.push_back("quest_right/velocity_valid");

  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::INDIVIDUAL,
    interfaces
  };
}


bool OculusBroadcaster::find_interface_indices(
  const std::string & prefix,
  HandInterfaces & hand)
{
  for (std::size_t i = 0; i < state_interfaces_.size(); ++i)
  {
    const auto & interface = state_interfaces_[i];

    const std::string full_name = interface.get_name();

    if (full_name == prefix + "/position.x")
      hand.position_x = i;
    else if (full_name == prefix + "/position.y")
      hand.position_y = i;
    else if (full_name == prefix + "/position.z")
      hand.position_z = i;

    else if (full_name == prefix + "/orientation.x")
      hand.orientation_x = i;
    else if (full_name == prefix + "/orientation.y")
      hand.orientation_y = i;
    else if (full_name == prefix + "/orientation.z")
      hand.orientation_z = i;
    else if (full_name == prefix + "/orientation.w")
      hand.orientation_w = i;

    else if (full_name == prefix + "/joystick.x")
      hand.joystick_x = i;
    else if (full_name == prefix + "/joystick.y")
      hand.joystick_y = i;

    else if (full_name == prefix + "/trigger")
      hand.trigger = i;
    else if (full_name == prefix + "/grip")
      hand.grip = i;

    // Left: X / Y
    else if (
      prefix == "quest_left" &&
      full_name == prefix + "/button.x")
      hand.button_1 = i;

    else if (
      prefix == "quest_left" &&
      full_name == prefix + "/button.y")
      hand.button_2 = i;

    // Right: A / B
    else if (
      prefix == "quest_right" &&
      full_name == prefix + "/button.a")
      hand.button_1 = i;

    else if (
      prefix == "quest_right" &&
      full_name == prefix + "/button.b")
      hand.button_2 = i;

    else if (full_name == prefix + "/button.joystick")
      hand.button_joystick = i;

    else if (full_name == prefix + "/button.trigger")
      hand.button_trigger = i;

    else if (full_name == prefix + "/button.grip")
      hand.button_grip = i;

    else if (full_name == prefix + "/button.thumb_up")
      hand.button_thumb_up = i;

    else if (full_name == prefix + "/position_tracked")
      hand.position_tracked = i;

    else if (full_name == prefix + "/velocity_valid")
      hand.velocity_valid = i;

    for (std::size_t k = 0; k < kVelocityInterfaces.size(); ++k)
    {
      if (full_name == prefix + "/" + kVelocityInterfaces[k])
        hand.velocity[k] = i;
    }
  }

  bool velocity_ok = has_index(hand.velocity_valid);
  for (const auto index : hand.velocity)
    velocity_ok = velocity_ok && has_index(index);

  const bool pose_ok =
    has_index(hand.position_x) &&
    has_index(hand.position_y) &&
    has_index(hand.position_z) &&
    has_index(hand.orientation_x) &&
    has_index(hand.orientation_y) &&
    has_index(hand.orientation_z) &&
    has_index(hand.orientation_w);

  const bool joystick_ok =
    has_index(hand.joystick_x) &&
    has_index(hand.joystick_y);

  const bool analog_ok =
    has_index(hand.trigger) &&
    has_index(hand.grip);

  const bool buttons_ok =
    has_index(hand.button_1) &&
    has_index(hand.button_2) &&
    has_index(hand.button_joystick) &&
    has_index(hand.button_trigger) &&
    has_index(hand.button_grip) &&
    has_index(hand.button_thumb_up);

  const bool all_found =
    pose_ok && joystick_ok && analog_ok && buttons_ok && velocity_ok && has_index(hand.position_tracked);

  if (!all_found)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Missing state interfaces for %s",
      prefix.c_str());
  }

  return all_found;
}


controller_interface::CallbackReturn OculusBroadcaster::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Activating OculusBroadcaster with %zu state interfaces",
    state_interfaces_.size());

  for (std::size_t i = 0; i < state_interfaces_.size(); ++i)
  {
    if (state_interfaces_[i].get_name() == "quest_sample/seq") sample_seq_ = i;
    else if (state_interfaces_[i].get_name() == "quest_sample/stamp") sample_stamp_ = i;
  }
  if (!has_index(sample_seq_) || !has_index(sample_stamp_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Missing state interfaces quest_sample/seq, quest_sample/stamp");
    return controller_interface::CallbackReturn::ERROR;
  }
  last_seq_ = 0.0;

  if (!find_interface_indices("quest_left", left_))
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!find_interface_indices("quest_right", right_))
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Oculus interfaces successfully mapped.");

  return controller_interface::CallbackReturn::SUCCESS;
}


controller_interface::CallbackReturn OculusBroadcaster::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}


double OculusBroadcaster::get_value_or_zero(std::size_t index) const
{
  if (index == INVALID_INDEX)
  {
    return 0.0;
  }

  const auto value = state_interfaces_[index].get_optional();

  if (value.has_value())
  {
    return *value;
  }

  return 0.0;
}


void OculusBroadcaster::publish_twist(
  const HandInterfaces & hand,
  const rclcpp::Time & stamp,
  const rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr & publisher) const
{
  if (get_value_or_zero(hand.velocity_valid) < 0.5)
    return;

  geometry_msgs::msg::TwistStamped twist;
  twist.header.stamp = stamp;
  twist.header.frame_id = "oculus";
  twist.twist.linear.x = get_value_or_zero(hand.velocity[0]);
  twist.twist.linear.y = get_value_or_zero(hand.velocity[1]);
  twist.twist.linear.z = get_value_or_zero(hand.velocity[2]);
  twist.twist.angular.x = get_value_or_zero(hand.velocity[3]);
  twist.twist.angular.y = get_value_or_zero(hand.velocity[4]);
  twist.twist.angular.z = get_value_or_zero(hand.velocity[5]);
  publisher->publish(twist);
}


controller_interface::return_type OculusBroadcaster::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & /*period*/)
{
  // Poses: only on a new headset sample, stamped with its emit time. Joy: every cycle, as before
  // (the teleop dead-man times out on the Joy rate, not on the headset gaps).
  const double seq = get_value_or_zero(sample_seq_);
  const bool new_sample = seq != last_seq_ && seq > 0.0;
  last_seq_ = seq;
  const double sample_stamp = get_value_or_zero(sample_stamp_);
  const rclcpp::Time pose_time =
    sample_stamp > 0.0 ? rclcpp::Time(static_cast<int64_t>(sample_stamp * 1e9), time.get_clock_type()) : time;

  // A pose is only published while the headset cameras measure that controller's position: on the
  // arm-model fallback (controller out of view) the position is made up, the teleop must not follow
  // it. Subscribers see a gap and hold their target.
  const bool left_tracked = get_value_or_zero(left_.position_tracked) > 0.5;
  const bool right_tracked = get_value_or_zero(right_.position_tracked) > 0.5;

  if (new_sample && left_tracked)
  {
    publish_twist(left_, pose_time, left_twist_pub_);

    geometry_msgs::msg::PoseStamped left_pose;

    left_pose.header.stamp = pose_time;
    left_pose.header.frame_id = "oculus";

    left_pose.pose.position.x =
      get_value_or_zero(left_.position_x);

    left_pose.pose.position.y =
      get_value_or_zero(left_.position_y);

    left_pose.pose.position.z =
      get_value_or_zero(left_.position_z);

    left_pose.pose.orientation.x =
      get_value_or_zero(left_.orientation_x);

    left_pose.pose.orientation.y =
      get_value_or_zero(left_.orientation_y);

    left_pose.pose.orientation.z =
      get_value_or_zero(left_.orientation_z);

    left_pose.pose.orientation.w =
      get_value_or_zero(left_.orientation_w);

    left_pose_pub_->publish(left_pose);
  }

  if (new_sample && right_tracked)
  {
    publish_twist(right_, pose_time, right_twist_pub_);

    geometry_msgs::msg::PoseStamped right_pose;

    right_pose.header.stamp = pose_time;
    right_pose.header.frame_id = "oculus";

    right_pose.pose.position.x =
      get_value_or_zero(right_.position_x);

    right_pose.pose.position.y =
      get_value_or_zero(right_.position_y);

    right_pose.pose.position.z =
      get_value_or_zero(right_.position_z);

    right_pose.pose.orientation.x =
      get_value_or_zero(right_.orientation_x);

    right_pose.pose.orientation.y =
      get_value_or_zero(right_.orientation_y);

    right_pose.pose.orientation.z =
      get_value_or_zero(right_.orientation_z);

    right_pose.pose.orientation.w =
      get_value_or_zero(right_.orientation_w);

    right_pose_pub_->publish(right_pose);
  }

  sensor_msgs::msg::Joy left_joy;

  left_joy.header.stamp = time;

  left_joy.axes.resize(4);
  left_joy.buttons.resize(6);

  // Axes: 0=joystick.x, 1=joystick.y, 2=trigger, 3=grip
  left_joy.axes[0] =
    get_value_or_zero(left_.joystick_x);

  left_joy.axes[1] =
    get_value_or_zero(left_.joystick_y);

  left_joy.axes[2] =
    get_value_or_zero(left_.trigger);

  left_joy.axes[3] =
    get_value_or_zero(left_.grip);

  // Buttons (other nodes depend on these indices):
  // 0=X, 1=Y, 2=joystick click, 3=trigger, 4=grip, 5=thumb up

  left_joy.buttons[0] =
    static_cast<int>(get_value_or_zero(left_.button_1));

  left_joy.buttons[1] =
    static_cast<int>(get_value_or_zero(left_.button_2));

  left_joy.buttons[2] =
    static_cast<int>(get_value_or_zero(left_.button_joystick));

  left_joy.buttons[3] =
    static_cast<int>(get_value_or_zero(left_.button_trigger));

  left_joy.buttons[4] =
    static_cast<int>(get_value_or_zero(left_.button_grip));

  left_joy.buttons[5] =
    static_cast<int>(get_value_or_zero(left_.button_thumb_up));

  left_joy_pub_->publish(left_joy);

  sensor_msgs::msg::Joy right_joy;

  right_joy.header.stamp = time;

  right_joy.axes.resize(4);
  right_joy.buttons.resize(6);

  // Axes: 0=joystick.x, 1=joystick.y, 2=trigger, 3=grip
  right_joy.axes[0] =
    get_value_or_zero(right_.joystick_x);

  right_joy.axes[1] =
    get_value_or_zero(right_.joystick_y);

  right_joy.axes[2] =
    get_value_or_zero(right_.trigger);

  right_joy.axes[3] =
    get_value_or_zero(right_.grip);

  // Buttons (other nodes depend on these indices):
  // 0=A, 1=B, 2=joystick click, 3=trigger, 4=grip, 5=thumb up

  right_joy.buttons[0] =
    static_cast<int>(get_value_or_zero(right_.button_1));

  right_joy.buttons[1] =
    static_cast<int>(get_value_or_zero(right_.button_2));

  right_joy.buttons[2] =
    static_cast<int>(get_value_or_zero(right_.button_joystick));

  right_joy.buttons[3] =
    static_cast<int>(get_value_or_zero(right_.button_trigger));

  right_joy.buttons[4] =
    static_cast<int>(get_value_or_zero(right_.button_grip));

  right_joy.buttons[5] =
    static_cast<int>(get_value_or_zero(right_.button_thumb_up));

  right_joy_pub_->publish(right_joy);

  return controller_interface::return_type::OK;
}


}  // namespace oculus_broadcaster


PLUGINLIB_EXPORT_CLASS(
  oculus_broadcaster::OculusBroadcaster,
  controller_interface::ControllerInterface)
