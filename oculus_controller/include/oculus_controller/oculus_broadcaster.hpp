#pragma once

#include <cstddef>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

namespace oculus_broadcaster
{

class OculusBroadcaster : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t INVALID_INDEX =
    static_cast<std::size_t>(-1);

  struct HandInterfaces
  {
    std::size_t position_x = INVALID_INDEX;
    std::size_t position_y = INVALID_INDEX;
    std::size_t position_z = INVALID_INDEX;

    std::size_t orientation_x = INVALID_INDEX;
    std::size_t orientation_y = INVALID_INDEX;
    std::size_t orientation_z = INVALID_INDEX;
    std::size_t orientation_w = INVALID_INDEX;

    std::size_t joystick_x = INVALID_INDEX;
    std::size_t joystick_y = INVALID_INDEX;
    std::size_t trigger = INVALID_INDEX;
    std::size_t grip = INVALID_INDEX;

    std::size_t button_1 = INVALID_INDEX;
    std::size_t button_2 = INVALID_INDEX;
    std::size_t button_joystick = INVALID_INDEX;
    std::size_t button_trigger = INVALID_INDEX;
    std::size_t button_grip = INVALID_INDEX;
    std::size_t button_thumb_up = INVALID_INDEX;
    std::size_t position_tracked = INVALID_INDEX;

    // velocity.linear.x/y/z, velocity.angular.x/y/z
    std::size_t velocity[6] = {INVALID_INDEX, INVALID_INDEX, INVALID_INDEX, INVALID_INDEX, INVALID_INDEX, INVALID_INDEX};
    std::size_t velocity_valid = INVALID_INDEX;
  };

  bool find_interface_indices(
    const std::string & prefix,
    HandInterfaces & hand);

  double get_value_or_zero(std::size_t index) const;

  void publish_twist(
    const HandInterfaces & hand,
    const rclcpp::Time & stamp,
    const rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr & publisher) const;

  bool has_index(std::size_t index) const
    {
    return index != INVALID_INDEX;
    }

  HandInterfaces left_;
  HandInterfaces right_;

  // quest_sample/seq and /stamp: poses are published once per headset sample, stamped when the headset
  // emitted it (the controller manager polls faster than the headset streams; repeats are not published).
  std::size_t sample_seq_ = INVALID_INDEX;
  std::size_t sample_stamp_ = INVALID_INDEX;
  double last_seq_ = 0.0;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_pose_pub_;

  // Controller velocity of the same sample as the pose (same stamp), published just before it.
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr left_twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr right_twist_pub_;

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr left_joy_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr right_joy_pub_;
};

}  // namespace oculus_broadcaster