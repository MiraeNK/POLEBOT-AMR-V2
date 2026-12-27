#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace roboteq_canopen_driver
{

struct WheelChannelConfig
{
  std::string name;
  int         channel{1};        // 1 or 2 on Roboteq FBLG2360T
  int         command_sign{1};   // +1 or -1
  int         feedback_sign{1};  // +1 or -1
};

struct WheelChannelState
{
  double       target_wheel_rpm{0.0};
  double       applied_wheel_rpm{0.0};
  double       actual_wheel_rpm{0.0};
  int16_t      raw_motor_rpm{0};
  int32_t      encoder_count{0};
  int32_t      last_odom_encoder_count{0};
  bool         encoder_initialized{false};
  int16_t      motor_amps_deci{0};  // 0.1 A units
  rclcpp::Time last_feedback_time;
};

class RoboteqCanopenNode : public rclcpp::Node
{
public:
  explicit RoboteqCanopenNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~RoboteqCanopenNode() override;

private:
  // SocketCAN transport
  bool open_can_socket();
  void close_can_socket();
  void check_and_reconnect_can();
  bool is_can_interface_up(unsigned int & out_ifindex) const;
  void rx_loop();
  void handle_frame(uint32_t can_id, const uint8_t * data, uint8_t dlc);

  // Low-level CANopen helpers
  bool send_frame(uint32_t can_id, const std::vector<uint8_t> & data);
  bool send_nmt(uint8_t cmd, uint8_t node_id);
  bool sdo_download_u8(uint16_t index, uint8_t subindex, uint8_t val);
  bool sdo_download_u16(uint16_t index, uint8_t subindex, uint16_t val);
  bool sdo_download_u32(uint16_t index, uint8_t subindex, uint32_t val);
  bool sdo_download_i32(uint16_t index, uint8_t subindex, int32_t val);
  bool send_sdo_upload_request(uint16_t index, uint8_t subindex);

  // Roboteq configuration & commands
  void configure_pdo_mapping();
  void send_channel_commands(int32_t ch1_cmd, int32_t ch2_cmd);
  void send_estop();
  void send_release_estop();

  // Drive lifecycle actions
  void enable_drive();
  void disable_drive();
  void zero_drive();
  void reset_fault_drive();

  // Callbacks
  void cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg);
  void plc_motor_enable_cb(const std_msgs::msg::Bool::SharedPtr msg);
  void control_timer_cb();
  void status_timer_cb();
  void update_and_publish_odometry(const rclcpp::Time & now);

  // Conversion helpers
  int32_t wheel_rpm_to_roboteq_cmd(double wheel_rpm, int command_sign) const;
  static std::string decode_fault_flags(uint16_t ff);

  // SocketCAN state
  std::string      can_interface_{"can0"};
  uint8_t          node_id_{1};
  std::atomic<int> can_socket_{-1};
  unsigned int     bound_ifindex_{0};
  std::atomic_bool need_reconnect_{false};
  std::atomic_bool running_{false};
  std::thread      rx_thread_;
  std::mutex       tx_mutex_;

  // Channel configs & runtime state
  WheelChannelConfig left_cfg_;
  WheelChannelConfig right_cfg_;
  WheelChannelState  left_state_;
  WheelChannelState  right_state_;
  std::mutex         state_mutex_;

  // Controller telemetry
  uint16_t     fault_flags_{0};
  uint16_t     status_flags_{0};
  double       battery_volts_{0.0};
  bool         drive_enabled_{false};
  bool         tpdo1_active_{false};
  bool         tpdo2_active_{false};
  rclcpp::Time last_tpdo1_time_;
  rclcpp::Time last_tpdo2_time_;
  uint32_t     sdo_poll_tick_{0};

  // Parameters
  std::string command_mode_{"go"};  // "go" (0x2000, -1000..1000) or "speed" (0x2002, motor RPM)
  double      max_motor_rpm_{3000.0};
  int         max_go_command_{300};  // Safety cap for !G (-1000..1000)
  double      gear_ratio_{31.77};
  int         encoder_ppr_{1000};
  std::string odometry_source_{"encoder_counts"};  // "encoder_counts" or "rpm"
  double      wheel_radius_{0.079};
  double      wheel_base_{0.5473};
  double      command_timeout_s_{0.5};
  double      control_hz_{50.0};
  double      max_wheel_accel_rpm_per_s_{40.0};
  bool        auto_enable_{false};
  bool        require_plc_enable_{true};
  std::string plc_enable_topic_{"/plc/motor_enable"};
  double      plc_timeout_s_{0.5};
  bool        plc_msg_received_{false};
  bool        plc_motor_enabled_{false};
  bool        plc_estop_sent_{false};
  rclcpp::Time last_plc_msg_time_;
  bool        configure_pdo_on_start_{false};
  bool        use_sdo_feedback_{true};
  int         tpdo1_event_ms_{20};
  int         tpdo2_event_ms_{50};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  bool        publish_tf_{true};

  // Odometry state
  double       odom_x_{0.0};
  double       odom_y_{0.0};
  double       odom_theta_{0.0};
  rclcpp::Time odom_last_time_;
  rclcpp::Time last_command_time_;

  // ROS 2 interfaces
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr       plc_enable_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr      odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr       left_rpm_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr       right_rpm_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr        status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster>             tf_broadcaster_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_fault_srv_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace roboteq_canopen_driver
