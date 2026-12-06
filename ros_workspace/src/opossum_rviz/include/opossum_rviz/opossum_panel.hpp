// RViz panel for flying the child: Takeoff + Servo, E-Land and Kill buttons.
//
// Kill and E-Land publish straight to /gcs/<drone>/command, so they work with
// nothing else running. Takeoff + Servo goes to platform_servo_node
// (/gcs/servo/<drone>/takeoff) and is only enabled when its status is "ready".
// The drone name comes from the "Drone" key of the panel's RViz config.

#pragma once

#include <chrono>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

class QPushButton;
class QTimer;

namespace opossum_rviz
{

class OpossumPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit OpossumPanel(QWidget * parent = nullptr);
  ~OpossumPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onTakeoff();
  void onEland();
  void onKill();
  void refresh();

private:
  using Clock = std::chrono::steady_clock;

  void connectDrone();
  void sendCommand(const std::string & command, int repeat);

  rclcpp::Node::SharedPtr node_;
  std::string drone_ = "drone_1";

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr servo_status_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr takeoff_pub_;

  std::mutex mutex_;
  std::string servo_status_;
  std::optional<Clock::time_point> servo_status_time_;

  QPushButton * takeoff_button_;
  QPushButton * eland_button_;
  QPushButton * kill_button_;
  QTimer * refresh_timer_;
};

}  // namespace opossum_rviz
