// RViz panel for the Opossum GCS.
//
// Mission:    START / CANCEL the coordinator's ball-search mission (/coordinator/mission
//             action), with the current phase and the coordinator's last message.
// Parent:     E-LAND switches the parent's PX4 to AUTO.LAND through MAVROS; KILL force-
//             disarms it (MAV_CMD_COMPONENT_ARM_DISARM, 21196): motors off, even in flight.
// Child:      E-LAND and KILL publish straight to /gcs/<drone>/command, so they work
//             with nothing else running.
// Simulation: RESET SIM and NEW BALL drive sim_node (no effect without it).
//
// Config keys: "Drone" (the child, e.g. drone_1) and "Parent MAVROS" (e.g. /mavros).

#pragma once

#include <string>

#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <opossum_interfaces/action/mission.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

class QLabel;
class QPushButton;

namespace opossum_rviz
{

class OpossumPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  using Mission = opossum_interfaces::action::Mission;
  using MissionGoalHandle = rclcpp_action::ClientGoalHandle<Mission>;

  explicit OpossumPanel(QWidget * parent = nullptr);

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onStartMission();
  void onCancelMission();
  void onElandParent();
  void onKillParent();
  void onEland();
  void onKill();
  void onResetSim();
  void onNewBall();

private:
  void connectDrone();
  void connectParent();
  void connectMission();
  void sendCommand(const std::string & command, int repeat);
  int childId() const;
  // Safe from any thread: the label is updated on the GUI thread.
  void setLabel(QLabel * label, const QString & text);

  rclcpp::Node::SharedPtr node_;
  std::string drone_ = "drone_1";
  std::string parent_mavros_ = "/mavros";

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr parent_mode_client_;
  rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr parent_command_client_;
  rclcpp_action::Client<Mission>::SharedPtr mission_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr phase_sub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr sim_reset_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr sim_ball_pub_;

  QLabel * phase_label_;
  QLabel * status_label_;
  QPushButton * start_button_;
  QPushButton * cancel_button_;
  QPushButton * eland_parent_button_;
  QPushButton * kill_parent_button_;
  QPushButton * eland_button_;
  QPushButton * kill_button_;
  QPushButton * reset_sim_button_;
  QPushButton * new_ball_button_;
};

}  // namespace opossum_rviz
