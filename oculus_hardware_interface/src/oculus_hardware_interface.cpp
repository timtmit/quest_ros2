#include "oculus_hardware_interface/oculus_hardware_interface.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <variant>
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace oculus_hardware_interface
{

char OculusHardwareInterface::hand_char_from_sensor_name(const std::string & name)
{
  if (name.find("left") != std::string::npos) return 'l';
  if (name.find("right") != std::string::npos) return 'r';
  return '\0';
}

std::pair<std::string, int> OculusHardwareInterface::get_driver_key(const std::string & urdf_if, char hand)
{
  // "<hand>Vel vx vy vz wx wy wz"
  static const std::vector<std::string> velocity_ifs = {
    "velocity.linear.x", "velocity.linear.y", "velocity.linear.z",
    "velocity.angular.x", "velocity.angular.y", "velocity.angular.z"};
  const auto vel = std::find(velocity_ifs.begin(), velocity_ifs.end(), urdf_if);
  if (vel != velocity_ifs.end() && (hand == 'r' || hand == 'l')) {
    return {hand == 'r' ? "rightVel" : "leftVel", static_cast<int>(vel - velocity_ifs.begin())};
  }
  if (hand == 'r') {
    if (urdf_if == "button.a")         return {"A", -1};
    if (urdf_if == "button.b")         return {"B", -1};
    if (urdf_if == "button.thumb_up")  return {"RThU", -1};
    if (urdf_if == "button.joystick")  return {"RJ", -1};
    if (urdf_if == "button.grip")      return {"RG", -1};
    if (urdf_if == "button.trigger")   return {"RTr", -1};
    if (urdf_if == "joystick.x")       return {"rightJS", 0};
    if (urdf_if == "joystick.y")       return {"rightJS", 1};
    if (urdf_if == "trigger")          return {"rightTrig", 0};
    if (urdf_if == "grip")             return {"rightGrip", 0};
  } else if (hand == 'l') {
    if (urdf_if == "button.x")         return {"X", -1};
    if (urdf_if == "button.y")         return {"Y", -1};
    if (urdf_if == "button.thumb_up")  return {"LThU", -1};
    if (urdf_if == "button.joystick")  return {"LJ", -1};
    if (urdf_if == "button.grip")      return {"LG", -1};
    if (urdf_if == "button.trigger")   return {"LTr", -1};
    if (urdf_if == "joystick.x")       return {"leftJS", 0};
    if (urdf_if == "joystick.y")       return {"leftJS", 1};
    if (urdf_if == "trigger")          return {"leftTrig", 0};
    if (urdf_if == "grip")             return {"leftGrip", 0};
  }
  return {"", -1};
}

hardware_interface::CallbackReturn OculusHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SensorInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
    return hardware_interface::CallbackReturn::ERROR;

  auto get_param = [this](const std::string & name, const std::string & default_value)
  {
    const auto it = info_.hardware_parameters.find(name);
    return (it != info_.hardware_parameters.end() && !it->second.empty()) ? it->second : default_value;
  };
  const std::string mode = get_param("controller_mode", "BOTH");
  if (mode == "LEFT") {
    controller_mode_ = oculus_reader::ControllerMode::LEFT;
  } else if (mode == "RIGHT") {
    controller_mode_ = oculus_reader::ControllerMode::RIGHT;
  } else if (mode == "BOTH") {
    controller_mode_ = oculus_reader::ControllerMode::BOTH;
  } else {
    RCLCPP_WARN(
      rclcpp::get_logger("OculusHardwareInterface"),
      "Invalid controller_mode '%s'. Defaulting to BOTH.",
      mode.c_str());

    controller_mode_ = oculus_reader::ControllerMode::BOTH;
  }
  ip_address_ = get_param("ip_address", "");
  std::string port_str = get_param("port", "5555");
  try {
    port_ = std::stoi(port_str);
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      rclcpp::get_logger("OculusHardwareInterface"),
      "Invalid port parameter '%s'. Defaulting to 5555. Details: %s",
      port_str.c_str(), e.what());
    port_ = 5555;
  }

  apk_name_ = get_param("apk_name", "com.rail.oculus.teleop");
  // Put the headset back to sleep when the hardware is deactivated? Default no: once asleep, its
  // position tracking only restarts after the headset moves (the next run would get no measured
  // controller pose while it lies on the table).
  {
    std::string value = get_param("restore_sleep", "false");  // xacro writes True/False
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    restore_sleep_ = value == "true";
  }

  size_t total_ifs = 0;
  for (const auto & s : info_.sensors) total_ifs += s.state_interfaces.size();
  state_values_data_.resize(total_ifs, 0.0);
  state_interfaces_names_.reserve(total_ifs);

  size_t idx = 0;
  for (const auto & sensor : info_.sensors) {
    SensorCache cache;
    cache.hand = hand_char_from_sensor_name(sensor.name);

    for (const auto & sif : sensor.state_interfaces) {
      state_interfaces_names_.push_back(sensor.name + "/" + sif.name);
      double* ptr = &state_values_data_[idx];

      if (sensor.name == "quest_sample") {
        if (sif.name == "seq") sample_seq_ = ptr;
        else if (sif.name == "stamp") sample_stamp_ = ptr;
      }
      else if (sif.name == "position.x") cache.pose.px = ptr;
      else if (sif.name == "position.y") cache.pose.py = ptr;
      else if (sif.name == "position.z") cache.pose.pz = ptr;
      else if (sif.name == "orientation.x") cache.pose.qx = ptr;
      else if (sif.name == "orientation.y") cache.pose.qy = ptr;
      else if (sif.name == "orientation.z") cache.pose.qz = ptr;
      else if (sif.name == "orientation.w") cache.pose.qw = ptr;
      else if (sif.name == "position_tracked") cache.position_tracked = ptr;
      else if (sif.name == "velocity_valid") cache.velocity_valid = ptr;
      else {
        auto [dk, di] = get_driver_key(sif.name, cache.hand);
        if (!dk.empty()) cache.oculus_key_to_interfaces[dk].push_back({ptr, di});
      }
      idx++;
    }
    sensors_cache_.push_back(cache);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

void OculusHardwareInterface::update_pose(const SensorCache & cache, const OculusReader::Transforms & transforms)
{
  auto it = transforms.find(cache.hand);
  if (it == transforms.end()) return;

  const auto & t = it->second;
  const Eigen::Vector3d pos = t.block<3,1>(0,3);
  const Eigen::Quaterniond quat(Eigen::Matrix3d(t.block<3,3>(0,0)));

  if (cache.pose.px) *cache.pose.px = pos.x();
  if (cache.pose.py) *cache.pose.py = pos.y();
  if (cache.pose.pz) *cache.pose.pz = pos.z();
  if (cache.pose.qx) *cache.pose.qx = quat.x();
  if (cache.pose.qy) *cache.pose.qy = quat.y();
  if (cache.pose.qz) *cache.pose.qz = quat.z();
  if (cache.pose.qw) *cache.pose.qw = quat.w();
}

void OculusHardwareInterface::update_buttons(const SensorCache & cache, const oculus_reader::Buttons & buttons)
{
  for (const auto & [driver_key, interfaces] : cache.oculus_key_to_interfaces) {
    auto it = buttons.find(driver_key);
    if (it == buttons.end()) continue;

    for (const auto & iface : interfaces) {
      if (std::holds_alternative<bool>(it->second)) {
        *iface.val_ptr = std::get<bool>(it->second) ? 1.0 : 0.0;
      } else {
        const auto & vec = std::get<std::vector<double>>(it->second);
        if (iface.axis_index >= 0 && (size_t)iface.axis_index < vec.size()) {
          *iface.val_ptr = vec[iface.axis_index];
        }
      }
    }
  }
}

double OculusHardwareInterface::position_tracked(char hand, const OculusReader::Sample & sample)
{
  // No pose in the sample: the headset has no valid pose for this controller at all.
  if (sample.transforms.find(hand) == sample.transforms.end()) return 0.0;
  // Measured by the headset cameras, or estimated (arm model, controller out of view)? An APK
  // that doesn't send the flag can't tell: count the pose as tracked, as before.
  const auto it = sample.buttons.find(hand == 'r' ? "rightPosTracked" : "leftPosTracked");
  if (it == sample.buttons.end() || !std::holds_alternative<std::vector<double>>(it->second)) return 1.0;
  const auto & values = std::get<std::vector<double>>(it->second);
  return (!values.empty() && values[0] > 0.5) ? 1.0 : 0.0;
}

hardware_interface::return_type OculusHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!reader_) return hardware_interface::return_type::OK;
  const auto sample = reader_->get_sample();

  for (const auto & cache : sensors_cache_) {
    if (cache.hand != '\0') update_pose(cache, sample.transforms);
    update_buttons(cache, sample.buttons);
    if (cache.position_tracked) *cache.position_tracked = position_tracked(cache.hand, sample);
    // A sample without velocity leaves the previous values in place: flag them as stale.
    if (cache.velocity_valid) {
      *cache.velocity_valid = sample.buttons.count(cache.hand == 'r' ? "rightVel" : "leftVel") ? 1.0 : 0.0;
    }
  }
  if (sample_seq_) *sample_seq_ = static_cast<double>(sample.seq);
  if (sample_stamp_) *sample_stamp_ = sample.stamp;
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn OculusHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
  try {
    reader_ = std::make_unique<OculusReader>(ip_address_, port_, apk_name_, false, true, controller_mode_);
    reader_->set_restore_sleep_on_stop(restore_sleep_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      rclcpp::get_logger("OculusHardwareInterface"),
      "Failed to activate OculusReader (ip='%s', port=%d, apk='%s'): %s",
      ip_address_.c_str(), port_, apk_name_.c_str(), e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OculusHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
  reader_.reset();
  std::fill(state_values_data_.begin(), state_values_data_.end(), 0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> OculusHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (size_t i = 0; i < state_values_data_.size(); ++i) {
    auto pos = state_interfaces_names_[i].find('/');
    interfaces.emplace_back(state_interfaces_names_[i].substr(0, pos), state_interfaces_names_[i].substr(pos + 1), &state_values_data_[i]);
  }
  return interfaces;
}

} // namespace oculus_hardware_interface

PLUGINLIB_EXPORT_CLASS(oculus_hardware_interface::OculusHardwareInterface, hardware_interface::SensorInterface)