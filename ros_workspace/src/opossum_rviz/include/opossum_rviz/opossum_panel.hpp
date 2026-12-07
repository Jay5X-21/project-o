// RViz panel for flying the child: E-Land and Kill buttons.
//
// Both publish straight to /gcs/<drone>/command, so they work with nothing
// else running. The drone name comes from the "Drone" key of the panel's RViz
// config.

#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

class QPushButton;

namespace opossum_rviz
{

class OpossumPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit OpossumPanel(QWidget * parent = nullptr);

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onEland();
  void onKill();

private:
  void connectDrone();
  void sendCommand(const std::string & command, int repeat);

  rclcpp::Node::SharedPtr node_;
  std::string drone_ = "drone_1";

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_;

  QPushButton * eland_button_;
  QPushButton * kill_button_;
};

}  // namespace opossum_rviz
