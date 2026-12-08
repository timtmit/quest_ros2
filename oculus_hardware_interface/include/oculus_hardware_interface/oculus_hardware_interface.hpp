#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <utility>

#include "hardware_interface/sensor_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "oculus_reader.hpp"

namespace oculus_hardware_interface
{

struct PosePointers {
  double* px = nullptr; double* py = nullptr; double* pz = nullptr;
  double* qx = nullptr; double* qy = nullptr; double* qz = nullptr; double* qw = nullptr;
};

struct ButtonPointers {
  double* val_ptr = nullptr;
  int axis_index = -1;
};

struct SensorCache {
  char hand;
  PosePointers pose;
  double* position_tracked = nullptr;  // 1 = position measured by the headset cameras
  double* velocity_valid = nullptr;    // 1 = velocity.* belong to the current sample
  std::unordered_map<std::string, std::vector<ButtonPointers>> oculus_key_to_interfaces;
};

class OculusHardwareInterface : public hardware_interface::SensorInterface
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static char hand_char_from_sensor_name(const std::string & sensor_name);
  static std::pair<std::string, int> get_driver_key(const std::string & urdf_if, char hand);

  void update_pose(const SensorCache & cache, const OculusReader::Transforms & transforms);
  void update_buttons(const SensorCache & cache, const oculus_reader::Buttons & buttons);
  static double position_tracked(char hand, const OculusReader::Sample & sample);

  std::string ip_address_;
  int port_{5555};
  std::string apk_name_{"com.rail.oculus.teleop"};
  bool restore_sleep_ = false;  // headset back to sleep on deactivate
  oculus_reader::ControllerMode controller_mode_;

  std::unique_ptr<OculusReader> reader_;
  std::vector<double> state_values_data_;
  std::vector<std::string> state_interfaces_names_;
  std::vector<SensorCache> sensors_cache_;
  double* sample_seq_ = nullptr;    // quest_sample/seq
  double* sample_stamp_ = nullptr;  // quest_sample/stamp
};

} // namespace oculus_hardware_interface