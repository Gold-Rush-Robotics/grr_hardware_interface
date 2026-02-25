#pragma once
#include "grr_hardware/base_hardware_interface.hpp"
#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp>
#include <sys/socket.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <map>
#include <unordered_map>
#include <unordered_set>

namespace grr_hardware
{
class CanInterface : public BaseDriveHardware
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  // CAN communication settings
  std::string can_interface_name_ = "can0"; // Default interface
  int socket_fd_ = -1;

  struct CanIds
  {
    uint32_t cmd_id = 0;
    uint32_t fb_id = 0;
  };

  // Joint name mappings
  std::unordered_map<std::string, std::string> ros_to_can_joint_names_;
  std::unordered_map<std::string, std::string> can_to_ros_joint_names_;

  // Per-CAN joint IDs and behavior
  std::unordered_map<std::string, CanIds> can_joint_ids_;
  std::unordered_set<uint32_t> feedback_ids_;
  std::unordered_set<std::string> invert_can_joints_;

  // Joint indices to control
  std::vector<size_t> controlled_joint_indices_;

  // Utility
  bool open_can_socket(const std::string & interface_name);
  void close_can_socket();
};
} // namespace grr_hardware