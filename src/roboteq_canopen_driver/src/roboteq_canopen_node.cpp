#include "roboteq_canopen_driver/roboteq_canopen_node.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace roboteq_canopen_driver
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

inline int16_t read_le_i16(const uint8_t * p)
{
  uint16_t v = static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  return static_cast<int16_t>(v);
}

inline uint16_t read_le_u16(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline int32_t read_le_i32(const uint8_t * p)
{
  uint32_t v = static_cast<uint32_t>(p[0]) |
               (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) |
               (static_cast<uint32_t>(p[3]) << 24);
  return static_cast<int32_t>(v);
}
}  // namespace

RoboteqCanopenNode::RoboteqCanopenNode(const rclcpp::NodeOptions & options)
: Node("roboteq_canopen_node", options)
{
  // Declare parameters
  can_interface_ = this->declare_parameter<std::string>("can_interface", "can0");
  node_id_ = static_cast<uint8_t>(this->declare_parameter<int>("node_id", 1));

  command_mode_ = this->declare_parameter<std::string>("command_mode", "go");
  max_motor_rpm_ = this->declare_parameter<double>("max_motor_rpm", 3000.0);
  max_go_command_ = this->declare_parameter<int>("max_go_command", 300);
  gear_ratio_ = this->declare_parameter<double>("gear_ratio", 31.77);
  encoder_ppr_ = this->declare_parameter<int>("encoder_ppr", 1000);
  odometry_source_ = this->declare_parameter<std::string>("odometry_source", "encoder_counts");

  wheel_radius_ = this->declare_parameter<double>("wheel_radius", 0.079);
  wheel_base_ = this->declare_parameter<double>("wheel_base", 0.5473);
  command_timeout_s_ = this->declare_parameter<double>("command_timeout_s", 0.5);
  control_hz_ = this->declare_parameter<double>("control_hz", 50.0);
  max_wheel_accel_rpm_per_s_ = this->declare_parameter<double>("max_wheel_accel_rpm_per_s", 40.0);

  auto_enable_ = this->declare_parameter<bool>("auto_enable", false);
  require_plc_enable_ = this->declare_parameter<bool>("require_plc_enable", true);
  plc_enable_topic_ = this->declare_parameter<std::string>("plc_enable_topic", "/plc/motor_enable");
  plc_timeout_s_ = this->declare_parameter<double>("plc_timeout_s", 0.5);
  configure_pdo_on_start_ = this->declare_parameter<bool>("configure_pdo_on_start", false);
  use_sdo_feedback_ = this->declare_parameter<bool>("use_sdo_feedback", true);
  tpdo1_event_ms_ = this->declare_parameter<int>("tpdo1_event_ms", 20);
  tpdo2_event_ms_ = this->declare_parameter<int>("tpdo2_event_ms", 50);

  odom_frame_id_ = this->declare_parameter<std::string>("odom_frame_id", "odom");
  base_frame_id_ = this->declare_parameter<std::string>("base_frame_id", "base_link");
  publish_tf_ = this->declare_parameter<bool>("publish_tf", true);

  left_cfg_.name = "left";
  left_cfg_.channel = this->declare_parameter<int>("left.channel", 2);
  left_cfg_.command_sign = this->declare_parameter<int>("left.command_sign", 1);
  left_cfg_.feedback_sign = this->declare_parameter<int>("left.feedback_sign", 1);

  right_cfg_.name = "right";
  right_cfg_.channel = this->declare_parameter<int>("right.channel", 1);
  right_cfg_.command_sign = this->declare_parameter<int>("right.command_sign", -1);
  right_cfg_.feedback_sign = this->declare_parameter<int>("right.feedback_sign", -1);

  if (gear_ratio_ <= 0.0) {
    gear_ratio_ = 1.0;
  }
  if (control_hz_ < 5.0) {
    control_hz_ = 50.0;
  }
  max_go_command_ = std::clamp(max_go_command_, 10, 1000);

  const auto now = this->now();
  odom_last_time_ = now;
  last_command_time_ = now;
  last_tpdo1_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
  last_tpdo2_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
  last_plc_msg_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
  left_state_.last_feedback_time = now;
  right_state_.last_feedback_time = now;

  // ROS 2 interfaces
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    std::bind(&RoboteqCanopenNode::cmd_vel_cb, this, std::placeholders::_1));

  if (require_plc_enable_) {
    plc_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      plc_enable_topic_, 10,
      std::bind(&RoboteqCanopenNode::plc_motor_enable_cb, this, std::placeholders::_1));
  }

  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 20);
  left_rpm_pub_ = this->create_publisher<std_msgs::msg::Float64>("~/left_actual_rpm", 10);
  right_rpm_pub_ = this->create_publisher<std_msgs::msg::Float64>("~/right_actual_rpm", 10);
  status_pub_ = this->create_publisher<std_msgs::msg::String>("~/status", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  enable_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/enable",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      if (require_plc_enable_) {
        std::lock_guard<std::mutex> lk(state_mutex_);
        if (!plc_motor_enabled_) {
          res->success = false;
          res->message = "Blocked by PLC E-Stop (D0/M100=0). Press physical START (X2) on FX5U PLC.";
          return;
        }
      }
      enable_drive();
      res->success = true;
      res->message = "Roboteq FBLG2360T enabled (!MG sent)";
    });

  disable_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/disable",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      disable_drive();
      res->success = true;
      res->message = "Roboteq FBLG2360T disabled (zero + !EX sent)";
    });

  zero_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/zero",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      zero_drive();
      res->success = true;
      res->message = "Roboteq velocity targets zeroed";
    });

  reset_fault_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/reset_fault",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      if (require_plc_enable_) {
        std::lock_guard<std::mutex> lk(state_mutex_);
        if (!plc_motor_enabled_) {
          res->success = false;
          res->message = "Blocked by PLC E-Stop (D0/M100=0). Press physical START (X2) on FX5U PLC.";
          return;
        }
      }
      reset_fault_drive();
      res->success = true;
      res->message = "Roboteq fault release (!MG) sent";
    });

  // Always start RX thread so USB CANable hot-plug auto-reconnect works even if can0 starts offline
  running_.store(true);
  if (open_can_socket()) {
    if (configure_pdo_on_start_) {
      configure_pdo_mapping();
    } else {
      send_nmt(0x01, node_id_);
    }

    // Always start with zero command
    send_channel_commands(0, 0);
    if (require_plc_enable_) {
      send_estop();
      plc_estop_sent_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "require_plc_enable=true: Roboteq locked with !EX (0x200C) until %s == true (press X2 START on FX5U).",
        plc_enable_topic_.c_str());
    } else if (auto_enable_) {
      enable_drive();
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "auto_enable=false: motors are SAFE/DISABLED. Call ~/enable service to arm.");
    }
  } else {
    need_reconnect_.store(true);
    RCLCPP_WARN(
      this->get_logger(),
      "SocketCAN '%s' not ready at startup; auto-reconnect watcher active (will bind automatically once UP).",
      can_interface_.c_str());
  }
  rx_thread_ = std::thread(&RoboteqCanopenNode::rx_loop, this);

  auto ctrl_period = std::chrono::duration<double>(1.0 / control_hz_);
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(ctrl_period),
    std::bind(&RoboteqCanopenNode::control_timer_cb, this));

  status_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&RoboteqCanopenNode::status_timer_cb, this));

  RCLCPP_INFO(
    this->get_logger(),
    "RoboteqCanopenNode started (iface=%s, node_id=%u, mode=%s, odom=%s, "
    "wheel_r=%.4fm, wheel_base=%.4fm, gear=%.2f, ppr=%d, hz=%.1f)",
    can_interface_.c_str(), node_id_, command_mode_.c_str(), odometry_source_.c_str(),
    wheel_radius_, wheel_base_, gear_ratio_, encoder_ppr_, control_hz_);
}

RoboteqCanopenNode::~RoboteqCanopenNode()
{
  if (can_socket_.load() >= 0) {
    send_channel_commands(0, 0);
  }
  running_.store(false);
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  std::lock_guard<std::mutex> lk(tx_mutex_);
  close_can_socket();
}

bool RoboteqCanopenNode::is_can_interface_up(unsigned int & out_ifindex) const
{
  out_ifindex = ::if_nametoindex(can_interface_.c_str());
  if (out_ifindex == 0) {
    return false;
  }
  int probe = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (probe < 0) {
    return true;
  }
  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, can_interface_.c_str(), IFNAMSIZ - 1);
  bool up = false;
  if (::ioctl(probe, SIOCGIFFLAGS, &ifr) == 0) {
    up = (ifr.ifr_flags & IFF_UP) != 0;
  }
  ::close(probe);
  return up;
}

bool RoboteqCanopenNode::open_can_socket()
{
  int s = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (s < 0) {
    RCLCPP_ERROR(this->get_logger(), "socket(PF_CAN) failed: %s", std::strerror(errno));
    return false;
  }

  struct timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 100000;  // 100 ms read timeout for clean thread exit & hot-plug detection
  ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, can_interface_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "ioctl(SIOCGIFINDEX, %s) failed: %s",
      can_interface_.c_str(), std::strerror(errno));
    ::close(s);
    return false;
  }

  struct sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (::bind(s, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "bind(%s) failed: %s",
      can_interface_.c_str(), std::strerror(errno));
    ::close(s);
    return false;
  }

  bound_ifindex_ = static_cast<unsigned int>(ifr.ifr_ifindex);
  can_socket_.store(s);
  need_reconnect_.store(false);
  return true;
}

void RoboteqCanopenNode::close_can_socket()
{
  int fd = can_socket_.exchange(-1);
  if (fd >= 0) {
    ::close(fd);
  }
  bound_ifindex_ = 0;
}

void RoboteqCanopenNode::check_and_reconnect_can()
{
  unsigned int cur_idx = 0;
  const bool iface_up = is_can_interface_up(cur_idx);
  const int cur_fd = can_socket_.load();
  const bool idx_changed = (cur_fd >= 0) && (cur_idx != bound_ifindex_);

  if (cur_fd >= 0 && iface_up && !idx_changed && !need_reconnect_.load()) {
    return;  // Healthy and bound to active interface
  }

  // Close stale/dead socket if interface disappeared, went DOWN, or got a new USB ifindex
  if (cur_fd >= 0 && (!iface_up || idx_changed || need_reconnect_.load())) {
    RCLCPP_WARN(
      this->get_logger(),
      "[CAN HOT-PLUG] Interface '%s' changed/disconnected (old_idx=%u, cur_idx=%u, up=%s). Closing stale socket...",
      can_interface_.c_str(), bound_ifindex_, cur_idx, iface_up ? "true" : "false");
    {
      std::lock_guard<std::mutex> slk(state_mutex_);
      left_state_.encoder_initialized = false;
      right_state_.encoder_initialized = false;
    }
    std::lock_guard<std::mutex> lk(tx_mutex_);
    close_can_socket();
  }

  // Re-open automatically as soon as interface is UP again!
  if (iface_up && cur_idx != 0 && can_socket_.load() < 0) {
    bool opened = false;
    {
      std::lock_guard<std::mutex> lk(tx_mutex_);
      opened = open_can_socket();
    }
    if (opened) {
      RCLCPP_INFO(
        this->get_logger(),
        "[CAN HOT-PLUG] Auto-reconnected SocketCAN '%s' (ifindex=%u) cleanly!",
        can_interface_.c_str(), bound_ifindex_);
      if (configure_pdo_on_start_) {
        configure_pdo_mapping();
      } else {
        send_nmt(0x01, node_id_);
      }
      send_channel_commands(0, 0);
      bool plc_ok = false;
      {
        std::lock_guard<std::mutex> lk(state_mutex_);
        plc_ok = plc_motor_enabled_;
      }
      if (require_plc_enable_) {
        if (plc_ok) {
          send_release_estop();
          std::lock_guard<std::mutex> lk(state_mutex_);
          drive_enabled_ = true;
          plc_estop_sent_ = false;
        } else {
          send_estop();
          std::lock_guard<std::mutex> lk(state_mutex_);
          drive_enabled_ = false;
          plc_estop_sent_ = true;
        }
      } else if (auto_enable_) {
        enable_drive();
      }
    }
  }
}

bool RoboteqCanopenNode::send_frame(uint32_t can_id, const std::vector<uint8_t> & data)
{
  if (data.size() > 8) {
    return false;
  }
  struct can_frame frame;
  std::memset(&frame, 0, sizeof(frame));
  frame.can_id = can_id;
  frame.can_dlc = static_cast<uint8_t>(data.size());
  std::memcpy(frame.data, data.data(), data.size());

  std::lock_guard<std::mutex> lk(tx_mutex_);
  int fd = can_socket_.load();
  if (fd < 0) {
    return false;
  }
  ssize_t n = ::write(fd, &frame, sizeof(frame));
  if (n < 0) {
    if (errno == ENETDOWN || errno == ENODEV || errno == ENXIO || errno == EBADF) {
      need_reconnect_.store(true);
    }
    return false;
  }
  return n == static_cast<ssize_t>(sizeof(frame));
}

bool RoboteqCanopenNode::send_nmt(uint8_t cmd, uint8_t node_id)
{
  return send_frame(0x000, {cmd, node_id});
}

bool RoboteqCanopenNode::sdo_download_u8(uint16_t index, uint8_t subindex, uint8_t val)
{
  return send_frame(
    0x600u + node_id_,
    {0x2F, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>((index >> 8) & 0xFF),
     subindex, val, 0x00, 0x00, 0x00});
}

bool RoboteqCanopenNode::sdo_download_u16(uint16_t index, uint8_t subindex, uint16_t val)
{
  return send_frame(
    0x600u + node_id_,
    {0x2B, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>((index >> 8) & 0xFF),
     subindex,
     static_cast<uint8_t>(val & 0xFF), static_cast<uint8_t>((val >> 8) & 0xFF), 0x00, 0x00});
}

bool RoboteqCanopenNode::sdo_download_u32(uint16_t index, uint8_t subindex, uint32_t val)
{
  return send_frame(
    0x600u + node_id_,
    {0x23, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>((index >> 8) & 0xFF),
     subindex,
     static_cast<uint8_t>(val & 0xFF), static_cast<uint8_t>((val >> 8) & 0xFF),
     static_cast<uint8_t>((val >> 16) & 0xFF), static_cast<uint8_t>((val >> 24) & 0xFF)});
}

bool RoboteqCanopenNode::sdo_download_i32(uint16_t index, uint8_t subindex, int32_t val)
{
  return sdo_download_u32(index, subindex, static_cast<uint32_t>(val));
}

bool RoboteqCanopenNode::send_sdo_upload_request(uint16_t index, uint8_t subindex)
{
  return send_frame(
    0x600u + node_id_,
    {0x40, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>((index >> 8) & 0xFF),
     subindex, 0x00, 0x00, 0x00, 0x00});
}

void RoboteqCanopenNode::configure_pdo_mapping()
{
  auto pause = []() { std::this_thread::sleep_for(std::chrono::milliseconds(8)); };

  // Enter Pre-Operational for safe PDO remapping
  send_nmt(0x80, node_id_);
  pause();

  // TPDO1 (0x180 + node): Abs Encoder Counter Ch1 (0x2104:01, 32b) + Ch2 (0x2104:02, 32b)
  const uint32_t tpdo1_cob = 0x180u + node_id_;
  sdo_download_u32(0x1800, 1, tpdo1_cob | 0x80000000u); pause();
  sdo_download_u8(0x1A00, 0, 0); pause();
  sdo_download_u32(0x1A00, 1, 0x21040120u); pause();
  sdo_download_u32(0x1A00, 2, 0x21040220u); pause();
  sdo_download_u8(0x1A00, 0, 2); pause();
  sdo_download_u8(0x1800, 2, 255); pause();
  sdo_download_u16(0x1800, 5, static_cast<uint16_t>(tpdo1_event_ms_)); pause();
  sdo_download_u32(0x1800, 1, tpdo1_cob); pause();

  // TPDO2 (0x280 + node): Speed Ch1 (0x2103:01, 16b) + Speed Ch2 (0x2103:02, 16b)
  //                       + Fault Flags (0x2112:00, 16b) + Battery Volts (0x210D:02, 16b)
  const uint32_t tpdo2_cob = 0x280u + node_id_;
  sdo_download_u32(0x1801, 1, tpdo2_cob | 0x80000000u); pause();
  sdo_download_u8(0x1A01, 0, 0); pause();
  sdo_download_u32(0x1A01, 1, 0x21030110u); pause();
  sdo_download_u32(0x1A01, 2, 0x21030210u); pause();
  sdo_download_u32(0x1A01, 3, 0x21120010u); pause();
  sdo_download_u32(0x1A01, 4, 0x210D0210u); pause();
  sdo_download_u8(0x1A01, 0, 4); pause();
  sdo_download_u8(0x1801, 2, 255); pause();
  sdo_download_u16(0x1801, 5, static_cast<uint16_t>(tpdo2_event_ms_)); pause();
  sdo_download_u32(0x1801, 1, tpdo2_cob); pause();

  // Enable periodic Heartbeat (500 ms)
  sdo_download_u16(0x1017, 0, 500); pause();

  // Start Remote Node (Operational)
  send_nmt(0x01, node_id_);
  pause();

  RCLCPP_INFO(
    this->get_logger(),
    "Configured TPDO1 (%dms enc) & TPDO2 (%dms speed/fault/bat) on Node %u; NMT Operational sent.",
    tpdo1_event_ms_, tpdo2_event_ms_, node_id_);
}

void RoboteqCanopenNode::rx_loop()
{
  struct can_frame frame;
  while (running_.load()) {
    int fd = can_socket_.load();
    if (fd < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    ssize_t n = ::read(fd, &frame, sizeof(frame));
    if (n == static_cast<ssize_t>(sizeof(frame))) {
      if ((frame.can_id & CAN_ERR_FLAG) == 0) {
        handle_frame(frame.can_id & CAN_EFF_MASK, frame.data, frame.can_dlc);
      }
    } else if (n < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        need_reconnect_.store(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  }
}

void RoboteqCanopenNode::handle_frame(uint32_t can_id, const uint8_t * data, uint8_t dlc)
{
  const auto now = this->now();
  const uint32_t tpdo1_id = 0x180u + node_id_;
  const uint32_t tpdo2_id = 0x280u + node_id_;
  const uint32_t sdo_tx_id = 0x580u + node_id_;

  std::lock_guard<std::mutex> lk(state_mutex_);

  if (!use_sdo_feedback_ && can_id == tpdo1_id && dlc >= 8) {
    const int32_t enc_ch1 = read_le_i32(data);
    const int32_t enc_ch2 = read_le_i32(data + 4);
    if (left_cfg_.channel == 1) {
      left_state_.encoder_count = enc_ch1;
      right_state_.encoder_count = enc_ch2;
    } else {
      left_state_.encoder_count = enc_ch2;
      right_state_.encoder_count = enc_ch1;
    }
    if (!left_state_.encoder_initialized) {
      left_state_.last_odom_encoder_count = left_state_.encoder_count;
      left_state_.encoder_initialized = true;
    }
    if (!right_state_.encoder_initialized) {
      right_state_.last_odom_encoder_count = right_state_.encoder_count;
      right_state_.encoder_initialized = true;
    }
    left_state_.last_feedback_time = now;
    right_state_.last_feedback_time = now;
    last_tpdo1_time_ = now;
    tpdo1_active_ = true;
    return;
  }

  if (!use_sdo_feedback_ && can_id == tpdo2_id && dlc >= 8) {
    const int16_t rpm_ch1 = read_le_i16(data);
    const int16_t rpm_ch2 = read_le_i16(data + 2);
    fault_flags_ = read_le_u16(data + 4);
    battery_volts_ = static_cast<double>(read_le_u16(data + 6)) * 0.1;

    if (left_cfg_.channel == 1) {
      left_state_.raw_motor_rpm = rpm_ch1;
      right_state_.raw_motor_rpm = rpm_ch2;
    } else {
      left_state_.raw_motor_rpm = rpm_ch2;
      right_state_.raw_motor_rpm = rpm_ch1;
    }
    left_state_.actual_wheel_rpm =
      (static_cast<double>(left_state_.raw_motor_rpm) * left_cfg_.feedback_sign) / gear_ratio_;
    right_state_.actual_wheel_rpm =
      (static_cast<double>(right_state_.raw_motor_rpm) * right_cfg_.feedback_sign) / gear_ratio_;
    last_tpdo2_time_ = now;
    tpdo2_active_ = true;
    return;
  }

  // SDO upload response fallback (handles 0x2104, 0x2103, 0x2112, 0x210D, 0x2100)
  if (can_id == sdo_tx_id && dlc == 8 && (data[0] & 0xE0) == 0x40) {
    const uint16_t idx = read_le_u16(data + 1);
    const uint8_t sub = data[3];

    if (idx == 0x2104 && (sub == 1 || sub == 2)) {
      const int32_t enc = read_le_i32(data + 4);
      if (sub == left_cfg_.channel) {
        left_state_.encoder_count = enc;
        if (!left_state_.encoder_initialized) {
          left_state_.last_odom_encoder_count = enc;
          left_state_.encoder_initialized = true;
        }
        left_state_.last_feedback_time = now;
      } else if (sub == right_cfg_.channel) {
        right_state_.encoder_count = enc;
        if (!right_state_.encoder_initialized) {
          right_state_.last_odom_encoder_count = enc;
          right_state_.encoder_initialized = true;
        }
        right_state_.last_feedback_time = now;
      }
    } else if (idx == 0x2103 && (sub == 1 || sub == 2)) {
      const int16_t rpm = read_le_i16(data + 4);
      if (sub == left_cfg_.channel) {
        left_state_.raw_motor_rpm = rpm;
        left_state_.actual_wheel_rpm =
          (static_cast<double>(rpm) * left_cfg_.feedback_sign) / gear_ratio_;
      } else if (sub == right_cfg_.channel) {
        right_state_.raw_motor_rpm = rpm;
        right_state_.actual_wheel_rpm =
          (static_cast<double>(rpm) * right_cfg_.feedback_sign) / gear_ratio_;
      }
    } else if (idx == 0x2100 && (sub == 1 || sub == 2)) {
      const int16_t amps = read_le_i16(data + 4);
      if (sub == left_cfg_.channel) {
        left_state_.motor_amps_deci = amps;
      } else if (sub == right_cfg_.channel) {
        right_state_.motor_amps_deci = amps;
      }
    } else if (idx == 0x2112 && sub == 0) {
      fault_flags_ = read_le_u16(data + 4);
    } else if (idx == 0x2111 && sub == 0) {
      status_flags_ = read_le_u16(data + 4);
    } else if (idx == 0x210D && sub == 2) {
      battery_volts_ = static_cast<double>(read_le_u16(data + 4)) * 0.1;
    }
  }
}

void RoboteqCanopenNode::send_channel_commands(int32_t ch1_cmd, int32_t ch2_cmd)
{
  const uint16_t cmd_idx = (command_mode_ == "speed") ? 0x2002u : 0x2000u;
  sdo_download_i32(cmd_idx, 1, ch1_cmd);
  std::this_thread::sleep_for(std::chrono::microseconds(1500));
  sdo_download_i32(cmd_idx, 2, ch2_cmd);
}

void RoboteqCanopenNode::send_estop()
{
  send_channel_commands(0, 0);
  sdo_download_u8(0x200C, 0, 1);
}

void RoboteqCanopenNode::send_release_estop()
{
  sdo_download_u8(0x200D, 0, 1);
}

void RoboteqCanopenNode::enable_drive()
{
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    left_state_.target_wheel_rpm = 0.0;
    right_state_.target_wheel_rpm = 0.0;
    left_state_.applied_wheel_rpm = 0.0;
    right_state_.applied_wheel_rpm = 0.0;
    drive_enabled_ = true;
  }
  send_release_estop();
  send_channel_commands(0, 0);
  RCLCPP_INFO(this->get_logger(), "Roboteq FBLG2360T ENABLED.");
}

void RoboteqCanopenNode::disable_drive()
{
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    left_state_.target_wheel_rpm = 0.0;
    right_state_.target_wheel_rpm = 0.0;
    left_state_.applied_wheel_rpm = 0.0;
    right_state_.applied_wheel_rpm = 0.0;
    drive_enabled_ = false;
  }
  send_estop();
  RCLCPP_WARN(this->get_logger(), "Roboteq FBLG2360T DISABLED (!EX E-Stop engaged).");
}

void RoboteqCanopenNode::zero_drive()
{
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    left_state_.target_wheel_rpm = 0.0;
    right_state_.target_wheel_rpm = 0.0;
    left_state_.applied_wheel_rpm = 0.0;
    right_state_.applied_wheel_rpm = 0.0;
  }
  send_channel_commands(0, 0);
}

void RoboteqCanopenNode::reset_fault_drive()
{
  send_release_estop();
  send_channel_commands(0, 0);
  RCLCPP_INFO(this->get_logger(), "Sent !MG (release E-Stop / reset fault) to Roboteq.");
}

void RoboteqCanopenNode::plc_motor_enable_cb(const std_msgs::msg::Bool::SharedPtr msg)
{
  const auto now = this->now();
  const bool next_enable = msg->data;
  bool rising_edge = false;
  bool falling_edge = false;

  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    const bool prev_enable = plc_motor_enabled_;
    plc_msg_received_ = true;
    last_plc_msg_time_ = now;
    plc_motor_enabled_ = next_enable;

    if (!prev_enable && next_enable) {
      rising_edge = true;
    } else if (!next_enable && (prev_enable || drive_enabled_ || !plc_estop_sent_)) {
      falling_edge = true;
    }
  }

  if (falling_edge) {
    disable_drive();
    {
      std::lock_guard<std::mutex> lk(state_mutex_);
      plc_estop_sent_ = true;
    }
    RCLCPP_WARN(
      this->get_logger(),
      "[PLC INTERLOCK] E-STOP active -> sent 0x200C (!EX) Emergency Shutdown to Roboteq.");
  } else if (rising_edge) {
    enable_drive();
    {
      std::lock_guard<std::mutex> lk(state_mutex_);
      plc_estop_sent_ = false;
    }
    RCLCPP_INFO(
      this->get_logger(),
      "[PLC INTERLOCK] Clean rising edge D0: 0->1 -> sent 0x200D (!MG) Release Shutdown.");
  }
}

void RoboteqCanopenNode::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  const double v = msg->linear.x;
  const double w = msg->angular.z;

  const double v_left = v - (w * wheel_base_ * 0.5);
  const double v_right = v + (w * wheel_base_ * 0.5);

  const double wheel_circ = 2.0 * kPi * wheel_radius_;
  double left_rpm = (v_left / wheel_circ) * 60.0;
  double right_rpm = (v_right / wheel_circ) * 60.0;

  const double max_wheel_rpm = max_motor_rpm_ / gear_ratio_;
  left_rpm = std::clamp(left_rpm, -max_wheel_rpm, max_wheel_rpm);
  right_rpm = std::clamp(right_rpm, -max_wheel_rpm, max_wheel_rpm);

  std::lock_guard<std::mutex> lk(state_mutex_);
  left_state_.target_wheel_rpm = left_rpm;
  right_state_.target_wheel_rpm = right_rpm;
  last_command_time_ = this->now();
}

int32_t RoboteqCanopenNode::wheel_rpm_to_roboteq_cmd(double wheel_rpm, int command_sign) const
{
  const double motor_rpm = wheel_rpm * gear_ratio_ * static_cast<double>(command_sign);
  if (command_mode_ == "speed") {
    const double clamped = std::clamp(motor_rpm, -max_motor_rpm_, max_motor_rpm_);
    return static_cast<int32_t>(std::llround(clamped));
  }
  // Go command (!G 0x2000): scaled -1000..+1000 proportional to max_motor_rpm_, capped by max_go_command_
  const double ratio = (max_motor_rpm_ > 1e-3) ? (motor_rpm / max_motor_rpm_) : 0.0;
  const int32_t go_val = static_cast<int32_t>(std::llround(ratio * 1000.0));
  return std::clamp(go_val, -max_go_command_, max_go_command_);
}

void RoboteqCanopenNode::control_timer_cb()
{
  const auto now = this->now();
  const double dt = 1.0 / control_hz_;

  int32_t ch1_cmd = 0;
  int32_t ch2_cmd = 0;
  bool need_sdo_enc = false;
  bool need_sdo_telem = false;
  bool trigger_plc_timeout_estop = false;

  {
    std::lock_guard<std::mutex> lk(state_mutex_);

    // Fail-safe PLC heartbeat watchdog: if SLMP bridge stops publishing -> lock Roboteq!
    if (require_plc_enable_) {
      const bool timed_out =
        !plc_msg_received_ || ((now - last_plc_msg_time_).seconds() > plc_timeout_s_);
      if (timed_out) {
        if (plc_motor_enabled_ || drive_enabled_ || !plc_estop_sent_) {
          plc_motor_enabled_ = false;
          drive_enabled_ = false;
          left_state_.target_wheel_rpm = 0.0;
          right_state_.target_wheel_rpm = 0.0;
          left_state_.applied_wheel_rpm = 0.0;
          right_state_.applied_wheel_rpm = 0.0;
          plc_estop_sent_ = true;
          trigger_plc_timeout_estop = true;
        }
      }
    }

    // Watchdog timeout -> zero velocity
    if ((now - last_command_time_).seconds() > command_timeout_s_) {
      left_state_.target_wheel_rpm = 0.0;
      right_state_.target_wheel_rpm = 0.0;
    }

    // Slew-rate limiter
    auto ramp = [&](double target, double current) {
      if (!drive_enabled_) {
        return 0.0;
      }
      if (max_wheel_accel_rpm_per_s_ <= 0.0) {
        return target;
      }
      const double max_step = max_wheel_accel_rpm_per_s_ * dt;
      const double diff = target - current;
      if (std::abs(diff) <= max_step) {
        return target;
      }
      return current + (diff > 0.0 ? max_step : -max_step);
    };

    left_state_.applied_wheel_rpm = ramp(left_state_.target_wheel_rpm, left_state_.applied_wheel_rpm);
    right_state_.applied_wheel_rpm = ramp(right_state_.target_wheel_rpm, right_state_.applied_wheel_rpm);

    const int32_t left_cmd =
      drive_enabled_ ? wheel_rpm_to_roboteq_cmd(left_state_.applied_wheel_rpm, left_cfg_.command_sign) : 0;
    const int32_t right_cmd =
      drive_enabled_ ? wheel_rpm_to_roboteq_cmd(right_state_.applied_wheel_rpm, right_cfg_.command_sign) : 0;

    if (left_cfg_.channel == 1) {
      ch1_cmd = left_cmd;
      ch2_cmd = right_cmd;
    } else {
      ch1_cmd = right_cmd;
      ch2_cmd = left_cmd;
    }

    // Poll via SDO when use_sdo_feedback_ is enabled OR if TPDOs are stale
    if (use_sdo_feedback_ || last_tpdo1_time_.nanoseconds() == 0 || (now - last_tpdo1_time_).seconds() > 0.25) {
      tpdo1_active_ = false;
      need_sdo_enc = true;
    }
    if (use_sdo_feedback_ || last_tpdo2_time_.nanoseconds() == 0 || (now - last_tpdo2_time_).seconds() > 0.50) {
      tpdo2_active_ = false;
      need_sdo_telem = true;
    }
  }

  if (can_socket_ >= 0) {
    if (trigger_plc_timeout_estop) {
      send_estop();
      RCLCPP_ERROR(
        this->get_logger(),
        "[PLC WATCHDOG TIMEOUT] No %s for >%.2fs -> sent 0x200C (!EX) Emergency Shutdown!",
        plc_enable_topic_.c_str(), plc_timeout_s_);
    }
    send_channel_commands(ch1_cmd, ch2_cmd);

    // Lightweight spaced SDO polling (CiA-301 half-duplex friendly: 1.5ms spacing)
    if (need_sdo_enc) {
      std::this_thread::sleep_for(std::chrono::microseconds(1500));
      send_sdo_upload_request(0x2104, 1);
      std::this_thread::sleep_for(std::chrono::microseconds(1500));
      send_sdo_upload_request(0x2104, 2);
    }
    if (need_sdo_telem) {
      std::this_thread::sleep_for(std::chrono::microseconds(1500));
      const uint32_t slot = sdo_poll_tick_++ % 6;
      if (slot == 0) {
        send_sdo_upload_request(0x2103, 1);
      } else if (slot == 1) {
        send_sdo_upload_request(0x2103, 2);
      } else if (slot == 2) {
        send_sdo_upload_request(0x2112, 0);
      } else if (slot == 3) {
        send_sdo_upload_request(0x210D, 2);
      } else if (slot == 4) {
        send_sdo_upload_request(0x2100, 1);
      } else {
        send_sdo_upload_request(0x2100, 2);
      }
    }
  }

  update_and_publish_odometry(now);
}

void RoboteqCanopenNode::update_and_publish_odometry(const rclcpp::Time & now)
{
  const double dt = (now - odom_last_time_).seconds();
  if (dt <= 1e-4) {
    return;
  }
  odom_last_time_ = now;

  double ds_left = 0.0;
  double ds_right = 0.0;
  double left_rpm_out = 0.0;
  double right_rpm_out = 0.0;

  {
    std::lock_guard<std::mutex> lk(state_mutex_);

    if (odometry_source_ == "encoder_counts" && encoder_ppr_ > 0) {
      if (!left_state_.encoder_initialized || !right_state_.encoder_initialized) {
        ds_left = 0.0;
        ds_right = 0.0;
      } else {
        const int32_t dc_left =
          static_cast<int32_t>(left_state_.encoder_count - left_state_.last_odom_encoder_count);
        const int32_t dc_right =
          static_cast<int32_t>(right_state_.encoder_count - right_state_.last_odom_encoder_count);
        left_state_.last_odom_encoder_count = left_state_.encoder_count;
        right_state_.last_odom_encoder_count = right_state_.encoder_count;

        const double counts_per_wheel_rev = 4.0 * static_cast<double>(encoder_ppr_) * gear_ratio_;
        const double max_plausible_counts = counts_per_wheel_rev * 0.5;
        const double wheel_circ = 2.0 * kPi * wheel_radius_;
        if (std::abs(static_cast<double>(dc_left)) > max_plausible_counts ||
            std::abs(static_cast<double>(dc_right)) > max_plausible_counts)
        {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "[ODOM GUARD] Ignored implausible encoder jump (dc_l=%d, dc_r=%d) — re-baselined cleanly.",
            dc_left, dc_right);
          ds_left = 0.0;
          ds_right = 0.0;
          left_rpm_out = 0.0;
          right_rpm_out = 0.0;
        } else {
          ds_left = (static_cast<double>(dc_left * left_cfg_.feedback_sign) / counts_per_wheel_rev) * wheel_circ;
          ds_right = (static_cast<double>(dc_right * right_cfg_.feedback_sign) / counts_per_wheel_rev) * wheel_circ;

          left_rpm_out = (ds_left / wheel_circ) / dt * 60.0;
          right_rpm_out = (ds_right / wheel_circ) / dt * 60.0;
        }
      }
    } else {
      const double wheel_circ = 2.0 * kPi * wheel_radius_;
      left_rpm_out = left_state_.actual_wheel_rpm;
      right_rpm_out = right_state_.actual_wheel_rpm;
      ds_left = (left_rpm_out / 60.0) * wheel_circ * dt;
      ds_right = (right_rpm_out / 60.0) * wheel_circ * dt;
    }
  }

  const double ds = 0.5 * (ds_left + ds_right);
  const double dtheta = (ds_right - ds_left) / wheel_base_;
  const double v_linear = ds / dt;
  const double v_angular = dtheta / dt;

  // Midpoint integration
  const double theta_mid = odom_theta_ + 0.5 * dtheta;
  odom_x_ += ds * std::cos(theta_mid);
  odom_y_ += ds * std::sin(theta_mid);
  odom_theta_ = std::atan2(std::sin(odom_theta_ + dtheta), std::cos(odom_theta_ + dtheta));

  const double qz = std::sin(odom_theta_ * 0.5);
  const double qw = std::cos(odom_theta_ * 0.5);

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = now;
  odom.header.frame_id = odom_frame_id_;
  odom.child_frame_id = base_frame_id_;
  odom.pose.pose.position.x = odom_x_;
  odom.pose.pose.position.y = odom_y_;
  odom.pose.pose.orientation.z = qz;
  odom.pose.pose.orientation.w = qw;
  odom.twist.twist.linear.x = v_linear;
  odom.twist.twist.angular.z = v_angular;

  // Reasonable diagonal covariance for Nav2 / SLAM Toolbox
  odom.pose.covariance[0] = 0.01;
  odom.pose.covariance[7] = 0.01;
  odom.pose.covariance[35] = 0.03;
  odom.twist.covariance[0] = 0.01;
  odom.twist.covariance[35] = 0.03;

  odom_pub_->publish(odom);

  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = now;
    tf_msg.header.frame_id = odom_frame_id_;
    tf_msg.child_frame_id = base_frame_id_;
    tf_msg.transform.translation.x = odom_x_;
    tf_msg.transform.translation.y = odom_y_;
    tf_msg.transform.rotation.z = qz;
    tf_msg.transform.rotation.w = qw;
    tf_broadcaster_->sendTransform(tf_msg);
  }

  std_msgs::msg::Float64 lmsg;
  lmsg.data = left_rpm_out;
  left_rpm_pub_->publish(lmsg);

  std_msgs::msg::Float64 rmsg;
  rmsg.data = right_rpm_out;
  right_rpm_pub_->publish(rmsg);
}

std::string RoboteqCanopenNode::decode_fault_flags(uint16_t ff)
{
  if (ff == 0) {
    return "NONE";
  }
  std::vector<std::string> flags;
  if (ff & (1u << 0)) flags.emplace_back("OVERHEAT");
  if (ff & (1u << 1)) flags.emplace_back("OVERVOLTAGE");
  if (ff & (1u << 2)) flags.emplace_back("UNDERVOLTAGE");
  if (ff & (1u << 3)) flags.emplace_back("SHORT_CIRCUIT");
  if (ff & (1u << 4)) flags.emplace_back("ESTOP");
  if (ff & (1u << 5)) flags.emplace_back("MOTOR_SENSOR_FAULT");
  if (ff & (1u << 6)) flags.emplace_back("MOSFET_FAIL");
  if (ff & (1u << 7)) flags.emplace_back("DEFAULT_CONFIG");
  if (ff & (1u << 8)) flags.emplace_back("STO_FAULT");

  std::ostringstream oss;
  for (size_t i = 0; i < flags.size(); ++i) {
    if (i > 0) oss << "|";
    oss << flags[i];
  }
  return oss.str();
}

void RoboteqCanopenNode::status_timer_cb()
{
  // Auto-detect USB CANable unplug/replug (ifindex change or ENETDOWN) & rebind cleanly
  check_and_reconnect_can();

  std::ostringstream oss;
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    oss << std::fixed << std::setprecision(2)
        << "{"
        << "\"driver\":\"roboteq_fblg2360t\","
        << "\"online\":" << (can_socket_.load() >= 0 ? "true" : "false") << ","
        << "\"enabled\":" << (drive_enabled_ ? "true" : "false") << ","
        << "\"require_plc_enable\":" << (require_plc_enable_ ? "true" : "false") << ","
        << "\"plc_motor_enabled\":" << (plc_motor_enabled_ ? "true" : "false") << ","
        << "\"node_id\":" << static_cast<int>(node_id_) << ","
        << "\"tpdo1_active\":" << (tpdo1_active_ ? "true" : "false") << ","
        << "\"tpdo2_active\":" << (tpdo2_active_ ? "true" : "false") << ","
        << "\"fault_flags\":" << fault_flags_ << ","
        << "\"fault_text\":\"" << decode_fault_flags(fault_flags_) << "\","
        << "\"battery_volts\":" << battery_volts_ << ","
        << "\"left_enc\":" << left_state_.encoder_count << ","
        << "\"right_enc\":" << right_state_.encoder_count << ","
        << "\"left_rpm\":" << left_state_.actual_wheel_rpm << ","
        << "\"right_rpm\":" << right_state_.actual_wheel_rpm << ","
        << "\"left_amps\":" << (static_cast<double>(left_state_.motor_amps_deci) * 0.1) << ","
        << "\"right_amps\":" << (static_cast<double>(right_state_.motor_amps_deci) * 0.1)
        << "}";
  }

  std_msgs::msg::String msg;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

}  // namespace roboteq_canopen_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<roboteq_canopen_driver::RoboteqCanopenNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
