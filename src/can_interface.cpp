#include "grr_hardware/can_interface.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <sys/socket.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <algorithm>
#include <unordered_set>

namespace grr_hardware
{

namespace
{
std::string trim_copy(const std::string & value)
{
  const auto start = value.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) return "";
  const auto end = value.find_last_not_of(" \t\r\n");
  return value.substr(start, end - start + 1);
}

std::vector<std::string> split_list(const std::string & value, char delim)
{
  std::vector<std::string> out;
  std::string current;
  for (char ch : value)
  {
    if (ch == delim)
    {
      out.push_back(trim_copy(current));
      current.clear();
    }
    else
    {
      current.push_back(ch);
    }
  }
  out.push_back(trim_copy(current));
  out.erase(std::remove_if(out.begin(), out.end(), [](const std::string & s) { return s.empty(); }), out.end());
  return out;
}

bool parse_u32(const std::string & value, uint32_t & out)
{
  try
  {
    size_t idx = 0;
    unsigned long parsed = std::stoul(value, &idx, 0);
    if (idx != value.size()) return false;
    out = static_cast<uint32_t>(parsed);
    return true;
  }
  catch (const std::exception &)
  {
    return false;
  }
}
}  // namespace

hardware_interface::CallbackReturn CanInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  hardware_interface::CallbackReturn ret = BaseDriveHardware::on_init(info);
  if (ret != hardware_interface::CallbackReturn::SUCCESS)
  {
    RCLCPP_ERROR(node_->get_logger(), "BaseDriveHardware initialization failed");
    return ret;
  }

  const auto & params = info_.hardware_parameters;

  auto can_it = params.find("can_interface");
  if (can_it != params.end())
  {
    can_interface_name_ = trim_copy(can_it->second);
  }
  else
  {
    RCLCPP_WARN(node_->get_logger(), "Parameter 'can_interface' not found, using default: %s", can_interface_name_.c_str());
  }

  if (!open_can_socket(can_interface_name_))
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open CAN socket for interface %s", can_interface_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  ros_to_can_joint_names_.clear();
  can_to_ros_joint_names_.clear();
  can_joint_ids_.clear();
  feedback_ids_.clear();
  invert_can_joints_.clear();
  controlled_joint_indices_.clear();

  auto joint_map_it = params.find("joint_map");
  if (joint_map_it != params.end() && !trim_copy(joint_map_it->second).empty())
  {
    for (const auto & entry : split_list(joint_map_it->second, ','))
    {
      const auto sep = entry.find(':');
      if (sep == std::string::npos)
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid joint_map entry '%s' (expected ros:can)", entry.c_str());
        continue;
      }
      const std::string ros_name = trim_copy(entry.substr(0, sep));
      const std::string can_name = trim_copy(entry.substr(sep + 1));
      if (ros_name.empty() || can_name.empty())
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid joint_map entry '%s' (empty name)", entry.c_str());
        continue;
      }
      ros_to_can_joint_names_[ros_name] = can_name;
    }
  }

  auto can_id_it = params.find("can_id_map");
  if (can_id_it != params.end() && !trim_copy(can_id_it->second).empty())
  {
    for (const auto & entry : split_list(can_id_it->second, ','))
    {
      const auto parts = split_list(entry, ':');
      if (parts.size() != 3)
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid can_id_map entry '%s' (expected can:cmd:fb)", entry.c_str());
        continue;
      }
      uint32_t cmd_id = 0;
      uint32_t fb_id = 0;
      if (!parse_u32(parts[1], cmd_id) || !parse_u32(parts[2], fb_id))
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid can_id_map entry '%s' (bad ID)", entry.c_str());
        continue;
      }
      can_joint_ids_[parts[0]] = CanIds{cmd_id, fb_id};
      feedback_ids_.insert(fb_id);
    }
  }

  auto invert_it = params.find("invert_can_joints");
  if (invert_it != params.end() && !trim_copy(invert_it->second).empty())
  {
    for (const auto & entry : split_list(invert_it->second, ','))
    {
      invert_can_joints_.insert(entry);
    }
  }
  else
  {
    invert_can_joints_.insert("FR");
    invert_can_joints_.insert("RR");
  }

  std::vector<std::string> controlled_joint_names;
  auto controlled_it = params.find("controlled_joints");
  if (controlled_it != params.end() && !trim_copy(controlled_it->second).empty())
  {
    controlled_joint_names = split_list(controlled_it->second, ',');
  }
  else
  {
    controlled_joint_names = joint_names_;
  }

  bool mapping_error = false;
  for (const auto & ros_name : controlled_joint_names)
  {
    auto joint_it = std::find(joint_names_.begin(), joint_names_.end(), ros_name);
    if (joint_it == joint_names_.end())
    {
      RCLCPP_WARN(node_->get_logger(), "Controlled joint '%s' not found in URDF", ros_name.c_str());
      mapping_error = true;
      continue;
    }

    auto map_it = ros_to_can_joint_names_.find(ros_name);
    if (map_it == ros_to_can_joint_names_.end())
    {
      RCLCPP_WARN(node_->get_logger(), "No CAN joint mapping for '%s'", ros_name.c_str());
      mapping_error = true;
      continue;
    }

    const std::string & can_name = map_it->second;
    auto id_it = can_joint_ids_.find(can_name);
    if (id_it == can_joint_ids_.end())
    {
      RCLCPP_WARN(node_->get_logger(), "No CAN ID mapping for '%s' (joint '%s')", can_name.c_str(), ros_name.c_str());
      mapping_error = true;
      continue;
    }

    if (can_to_ros_joint_names_.count(can_name) && can_to_ros_joint_names_[can_name] != ros_name)
    {
      RCLCPP_WARN(node_->get_logger(), "CAN joint '%s' mapped to multiple ROS joints", can_name.c_str());
      mapping_error = true;
      continue;
    }

    can_to_ros_joint_names_[can_name] = ros_name;
    controlled_joint_indices_.push_back(static_cast<size_t>(std::distance(joint_names_.begin(), joint_it)));
  }

  if (controlled_joint_indices_.empty() || mapping_error)
  {
    RCLCPP_ERROR(node_->get_logger(), "Invalid CAN joint configuration; check parameters");
    close_can_socket();
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(node_->get_logger(), "Initialized CAN interface %s with %zu controlled joints",
              can_interface_name_.c_str(), controlled_joint_indices_.size());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type CanInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  struct can_frame frame;
  int nbytes = ::recv(socket_fd_, &frame, sizeof(struct can_frame), MSG_DONTWAIT);
  if (nbytes < 0)
  {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return hardware_interface::return_type::OK;
    RCLCPP_WARN(node_->get_logger(), "CAN read failed: %s", strerror(errno));
    return hardware_interface::return_type::ERROR;
  }
  if (nbytes < (int)sizeof(struct can_frame) || frame.can_dlc != 8) return hardware_interface::return_type::OK;

  if (feedback_ids_.find(frame.can_id) == feedback_ids_.end()) return hardware_interface::return_type::OK;

  float velocity;
  char joint_name_raw[5] = {0};
  memcpy(&velocity, frame.data, sizeof(float));
  memcpy(joint_name_raw, frame.data + 4, 4);

  std::string can_name = trim_copy(std::string(joint_name_raw, 4));
  auto can_it = can_to_ros_joint_names_.find(can_name);
  if (can_it == can_to_ros_joint_names_.end()) return hardware_interface::return_type::OK;

  auto ros_it = std::find(joint_names_.begin(), joint_names_.end(), can_it->second);
  if (ros_it == joint_names_.end()) return hardware_interface::return_type::OK;

  const size_t index = static_cast<size_t>(std::distance(joint_names_.begin(), ros_it));
  hw_state_velocities_[index] = velocity;
  hw_state_positions_[index] += velocity * 0.01;  // Placeholder integration
  RCLCPP_DEBUG(node_->get_logger(), "Feedback [0x%03X] %s -> %s: vel=%.2f",
               frame.can_id, can_name.c_str(), can_it->second.c_str(), velocity);

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CanInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  for (size_t idx : controlled_joint_indices_)
  {
    const std::string & ros_name = joint_names_[idx];
    auto it = ros_to_can_joint_names_.find(ros_name);
    if (it == ros_to_can_joint_names_.end())
    {
      RCLCPP_WARN(node_->get_logger(), "No CAN joint name mapping for %s", ros_name.c_str());
      continue;
    }

    const std::string & can_name = it->second;
    auto id_it = can_joint_ids_.find(can_name);
    if (id_it == can_joint_ids_.end())
    {
      RCLCPP_WARN(node_->get_logger(), "No CAN ID mapping for %s", can_name.c_str());
      continue;
    }

    float velocity = static_cast<float>(hw_commands_velocity_[idx]);
    if (invert_can_joints_.find(can_name) != invert_can_joints_.end())
      velocity = -velocity;

    struct can_frame frame{};
    frame.can_id = id_it->second.cmd_id;
    frame.can_dlc = 8;
    memcpy(frame.data, &velocity, sizeof(float));

    char name[4] = {' ', ' ', ' ', ' '};
    const size_t copy_len = std::min<size_t>(can_name.size(), 4);
    memcpy(name, can_name.data(), copy_len);
    memcpy(frame.data + 4, name, 4);

    int nbytes = ::write(socket_fd_, &frame, sizeof(frame));
    if (nbytes < 0)
    {
      RCLCPP_WARN(node_->get_logger(), "CAN write failed for %s (ID 0x%03X): %s",
                  ros_name.c_str(), frame.can_id, strerror(errno));
    }
    else
    {
      RCLCPP_DEBUG(node_->get_logger(), "Sent [0x%03X] %s -> %s: vel=%.2f",
                   frame.can_id, ros_name.c_str(), can_name.c_str(), velocity);
    }
  }
  return hardware_interface::return_type::OK;
}

bool CanInterface::open_can_socket(const std::string & interface_name)
{
  socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to create CAN socket: %s", strerror(errno));
    return false;
  }

  struct ifreq ifr;
  std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
  ifr.ifr_name[IFNAMSIZ - 1] = '\0';
  if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "ioctl SIOCGIFINDEX failed: %s", strerror(errno));
    close(socket_fd_);
    return false;
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "bind failed: %s", strerror(errno));
    close(socket_fd_);
    return false;
  }

  // Non-blocking read
  int flags = fcntl(socket_fd_, F_GETFL, 0);
  if (flags == -1 || fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK) == -1)
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set O_NONBLOCK: %s", strerror(errno));
    close(socket_fd_);
    return false;
  }

  return true;
}

void CanInterface::close_can_socket()
{
  if (socket_fd_ >= 0)
  {
    close(socket_fd_);
    socket_fd_ = -1;
  }
}

} // namespace grr_hardware

PLUGINLIB_EXPORT_CLASS(grr_hardware::CanInterface, hardware_interface::SystemInterface)