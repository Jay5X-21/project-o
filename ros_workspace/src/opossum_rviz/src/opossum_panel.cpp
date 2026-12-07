#include "opossum_rviz/opossum_panel.hpp"

#include <memory>
#include <string>

#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/config.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace opossum_rviz
{

namespace
{

constexpr int kKillRepeats = 5;   // the drone link is best-effort UDP: say it more than once
constexpr int kElandRepeats = 3;
constexpr int kRepeatSpacingMs = 80;
constexpr uint16_t kMavCmdComponentArmDisarm = 400;
constexpr float kForceDisarmMagic = 21196.0f;   // PX4: disarm even in flight

QString killStyle()
{
  return "QPushButton { background-color: #c62828; color: white; font-weight: bold;"
         " font-size: 20px; border: 3px solid #7f0000; }"
         "QPushButton:pressed { background-color: #7f0000; }";
}

QPushButton * makeButton(const QString & text, const QString & style, int height)
{
  auto * b = new QPushButton(text);
  b->setMinimumHeight(height);
  b->setStyleSheet(style);
  b->setFocusPolicy(Qt::NoFocus);   // no accidental space-bar presses
  return b;
}

QString buttonStyle(const QString & colour, const QString & pressed)
{
  return "QPushButton { background-color: " + colour + "; color: white; font-weight: bold; }"
         "QPushButton:pressed { background-color: " + pressed + "; }";
}

}  // namespace

OpossumPanel::OpossumPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout(this);

  // Mission
  auto * mission_box = new QGroupBox("Mission");
  auto * mission_layout = new QVBoxLayout(mission_box);
  phase_label_ = new QLabel("Phase: -");
  phase_label_->setStyleSheet("font-weight: bold; font-size: 14px;");
  status_label_ = new QLabel("Coordinator: waiting");
  status_label_->setWordWrap(true);
  start_button_ = makeButton("START MISSION", buttonStyle("#2e7d32", "#1b5e20"), 40);
  start_button_->setToolTip(
    "Child takes off and searches, then the parent. Both meet at the ball and land.");
  cancel_button_ = makeButton("CANCEL MISSION", buttonStyle("#616161", "#424242"), 34);
  cancel_button_->setToolTip("Stop the mission: the parent lands, then the child");
  auto * mission_buttons = new QHBoxLayout();
  mission_buttons->addWidget(start_button_, 2);
  mission_buttons->addWidget(cancel_button_, 1);
  mission_layout->addWidget(phase_label_);
  mission_layout->addWidget(status_label_);
  mission_layout->addLayout(mission_buttons);

  // Parent
  auto * parent_box = new QGroupBox("Parent");
  auto * parent_layout = new QVBoxLayout(parent_box);
  eland_parent_button_ = makeButton("E-LAND PARENT", buttonStyle("#ef6c00", "#bf360c"), 40);
  eland_parent_button_->setToolTip("MAVROS set_mode AUTO.LAND: PX4 land mode, in place");
  kill_parent_button_ = makeButton("KILL PARENT", killStyle(), 56);
  kill_parent_button_->setToolTip(
    "MAVROS force disarm (MAV_CMD_COMPONENT_ARM_DISARM, 21196): motors off now. The drone falls.");
  parent_layout->addWidget(eland_parent_button_);
  parent_layout->addWidget(kill_parent_button_);

  // Child
  auto * child_box = new QGroupBox("Child");
  auto * child_layout = new QVBoxLayout(child_box);
  eland_button_ = makeButton("E-LAND CHILD", buttonStyle("#ef6c00", "#bf360c"), 40);
  eland_button_->setToolTip("COMMAND_ELAND: PX4 land mode, in place");
  kill_button_ = makeButton("KILL CHILD", killStyle(), 56);
  kill_button_->setToolTip("COMMAND_KILL: cut the motors now. The drone falls.");
  child_layout->addWidget(eland_button_);
  child_layout->addWidget(kill_button_);

  // Simulation
  auto * sim_box = new QGroupBox("Simulation");
  auto * sim_layout = new QHBoxLayout(sim_box);
  reset_sim_button_ = makeButton("RESET SIM", "", 30);
  reset_sim_button_->setToolTip("sim_node: both drones back on the ground, child on the platform");
  new_ball_button_ = makeButton("NEW BALL", "", 30);
  new_ball_button_->setToolTip("sim_node: move the ball somewhere random in the field");
  sim_layout->addWidget(reset_sim_button_);
  sim_layout->addWidget(new_ball_button_);

  layout->addWidget(mission_box);
  layout->addWidget(parent_box);
  layout->addWidget(child_box);
  layout->addWidget(sim_box);
  layout->addStretch(1);

  connect(start_button_, &QPushButton::clicked, this, &OpossumPanel::onStartMission);
  connect(cancel_button_, &QPushButton::clicked, this, &OpossumPanel::onCancelMission);
  connect(eland_parent_button_, &QPushButton::clicked, this, &OpossumPanel::onElandParent);
  connect(kill_parent_button_, &QPushButton::clicked, this, &OpossumPanel::onKillParent);
  connect(eland_button_, &QPushButton::clicked, this, &OpossumPanel::onEland);
  connect(kill_button_, &QPushButton::clicked, this, &OpossumPanel::onKill);
  connect(reset_sim_button_, &QPushButton::clicked, this, &OpossumPanel::onResetSim);
  connect(new_ball_button_, &QPushButton::clicked, this, &OpossumPanel::onNewBall);
}

void OpossumPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  connectDrone();
  connectParent();
  connectMission();
}

void OpossumPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString drone;
  if (config.mapGetString("Drone", &drone) && !drone.isEmpty() &&
    drone.toStdString() != drone_)
  {
    drone_ = drone.toStdString();
    connectDrone();
  }
  QString mavros;
  if (config.mapGetString("Parent MAVROS", &mavros) && !mavros.isEmpty() &&
    mavros.toStdString() != parent_mavros_)
  {
    parent_mavros_ = mavros.toStdString();
    connectParent();
  }
}

void OpossumPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Drone", QString::fromStdString(drone_));
  config.mapSetValue("Parent MAVROS", QString::fromStdString(parent_mavros_));
}

void OpossumPanel::connectDrone()
{
  if (!node_) {
    return;
  }
  command_pub_.reset();

  const std::string d = drone_;
  try {
    command_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/gcs/" + d + "/command", rclcpp::QoS(10));
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(node_->get_logger(), "Opossum panel: bad drone name \"%s\": %s",
      d.c_str(), ex.what());
  }
}

void OpossumPanel::connectParent()
{
  if (!node_) {
    return;
  }
  parent_mode_client_.reset();
  parent_command_client_.reset();
  try {
    parent_mode_client_ = node_->create_client<mavros_msgs::srv::SetMode>(
      parent_mavros_ + "/set_mode");
    parent_command_client_ = node_->create_client<mavros_msgs::srv::CommandLong>(
      parent_mavros_ + "/cmd/command");
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(node_->get_logger(), "Opossum panel: bad MAVROS namespace \"%s\": %s",
      parent_mavros_.c_str(), ex.what());
  }
}

void OpossumPanel::connectMission()
{
  mission_client_ = rclcpp_action::create_client<Mission>(node_, "/coordinator/mission");
  phase_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/coordinator/state", rclcpp::QoS(10),
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      setLabel(phase_label_, "Phase: " + QString::fromStdString(msg->data));
    });
  sim_reset_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/sim/reset", rclcpp::QoS(10));
  sim_ball_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/sim/new_ball", rclcpp::QoS(10));
}

void OpossumPanel::setLabel(QLabel * label, const QString & text)
{
  // Queued onto the GUI thread; dropped if the panel is gone by then.
  QMetaObject::invokeMethod(this, [label, text]() {label->setText(text);}, Qt::QueuedConnection);
}

int OpossumPanel::childId() const
{
  // "drone_1" -> 1
  const auto underscore = drone_.rfind('_');
  try {
    return std::stoi(drone_.substr(underscore == std::string::npos ? 0 : underscore + 1));
  } catch (const std::exception &) {
    return 1;
  }
}

void OpossumPanel::sendCommand(const std::string & command, int repeat)
{
  if (!command_pub_) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = command;
  command_pub_->publish(msg);
  // Repeat on a timer instead of sleeping so the GUI never blocks.
  auto pub = command_pub_;
  for (int i = 1; i < repeat; ++i) {
    QTimer::singleShot(i * kRepeatSpacingMs, this, [pub, msg]() {pub->publish(msg);});
  }
  RCLCPP_INFO(node_->get_logger(), "Opossum panel: sent %s to %s",
    command.c_str(), drone_.c_str());
}

void OpossumPanel::onStartMission()
{
  if (!mission_client_ || !mission_client_->action_server_is_ready()) {
    setLabel(status_label_, "Coordinator is not running");
    return;
  }

  Mission::Goal goal;
  goal.child_id = childId();

  rclcpp_action::Client<Mission>::SendGoalOptions options;
  options.goal_response_callback = [this](MissionGoalHandle::SharedPtr handle) {
      setLabel(status_label_, handle ? "Mission accepted" :
        "Mission rejected: see the coordinator log (drones not ready?)");
    };
  options.feedback_callback =
    [this](MissionGoalHandle::SharedPtr, const std::shared_ptr<const Mission::Feedback> feedback) {
      setLabel(status_label_, QString::fromStdString(feedback->detail));
    };
  options.result_callback = [this](const MissionGoalHandle::WrappedResult & result) {
      const QString message = result.result ? QString::fromStdString(result.result->message) : "";
      setLabel(status_label_, (result.code == rclcpp_action::ResultCode::SUCCEEDED ? "Done: " :
        "Ended: ") + message);
    };

  mission_client_->async_send_goal(goal, options);
  setLabel(status_label_, "Mission requested");
  RCLCPP_INFO(node_->get_logger(), "Opossum panel: mission requested for child %d", goal.child_id);
}

void OpossumPanel::onCancelMission()
{
  if (!mission_client_ || !mission_client_->action_server_is_ready()) {
    setLabel(status_label_, "Coordinator is not running");
    return;
  }
  mission_client_->async_cancel_all_goals();
  setLabel(status_label_, "Cancel requested: parent lands, then child");
  RCLCPP_INFO(node_->get_logger(), "Opossum panel: mission cancel requested");
}

void OpossumPanel::onElandParent()
{
  if (!parent_mode_client_ || !parent_mode_client_->service_is_ready()) {
    setLabel(status_label_, "MAVROS set_mode is not available");
    RCLCPP_ERROR(node_->get_logger(), "Opossum panel: %s/set_mode is not available",
      parent_mavros_.c_str());
    return;
  }
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = "AUTO.LAND";
  parent_mode_client_->async_send_request(request);
  RCLCPP_INFO(node_->get_logger(), "Opossum panel: parent AUTO.LAND requested");
}

void OpossumPanel::onKillParent()
{
  if (!parent_command_client_ || !parent_command_client_->service_is_ready()) {
    setLabel(status_label_, "KILL PARENT: MAVROS cmd/command is not available");
    RCLCPP_ERROR(node_->get_logger(), "Opossum panel: %s/cmd/command is not available",
      parent_mavros_.c_str());
    return;
  }
  auto request = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
  request->command = kMavCmdComponentArmDisarm;
  request->param1 = 0.0f;   // disarm
  request->param2 = kForceDisarmMagic;
  parent_command_client_->async_send_request(
    request,
    [this](rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedFuture future) {
      const auto response = future.get();
      if (response->success) {
        setLabel(status_label_, "Parent KILLED: motors off");
      } else {
        setLabel(status_label_, QString("KILL PARENT refused by PX4 (result %1): press again")
          .arg(response->result));
      }
    });
  setLabel(status_label_, "KILL PARENT sent");
  RCLCPP_WARN(node_->get_logger(), "Opossum panel: parent force disarm (kill) sent");
}

void OpossumPanel::onEland()
{
  sendCommand("COMMAND_ELAND", kElandRepeats);
}

void OpossumPanel::onKill()
{
  sendCommand("COMMAND_KILL", kKillRepeats);
}

void OpossumPanel::onResetSim()
{
  sim_reset_pub_->publish(std_msgs::msg::Empty());
}

void OpossumPanel::onNewBall()
{
  sim_ball_pub_->publish(std_msgs::msg::Empty());
}

}  // namespace opossum_rviz

PLUGINLIB_EXPORT_CLASS(opossum_rviz::OpossumPanel, rviz_common::Panel)
