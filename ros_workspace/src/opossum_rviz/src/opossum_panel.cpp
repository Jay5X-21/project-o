#include "opossum_rviz/opossum_panel.hpp"

#include <memory>
#include <string>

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
constexpr double kServoStatusTimeout = 2.0;   // s; platform_servo publishes its status at 2 Hz

QPushButton * makeButton(const QString & text, const QString & style, int height)
{
  auto * b = new QPushButton(text);
  b->setMinimumHeight(height);
  b->setStyleSheet(style);
  b->setFocusPolicy(Qt::NoFocus);   // no accidental space-bar presses
  return b;
}

}  // namespace

OpossumPanel::OpossumPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout(this);

  takeoff_button_ = makeButton(
    "Takeoff + Servo",
    "QPushButton { font-weight: bold; }"
    "QPushButton:enabled { background-color: #1565c0; color: white; }", 44);
  takeoff_button_->setToolTip(
    "Arm, take off, hold search_height above the launch point for hold_time, then servo "
    "to hover_height above the platform centre (needs platform_servo status \"ready\")");
  takeoff_button_->setEnabled(false);

  eland_button_ = makeButton(
    "E-LAND",
    "QPushButton { background-color: #ef6c00; color: white; font-weight: bold; }", 44);
  eland_button_->setToolTip("COMMAND_ELAND: PX4 land mode, in place");

  kill_button_ = makeButton(
    "KILL",
    "QPushButton { background-color: #c62828; color: white; font-weight: bold;"
    " font-size: 20px; border: 3px solid #7f0000; }"
    "QPushButton:pressed { background-color: #7f0000; }", 64);
  kill_button_->setToolTip("COMMAND_KILL: cut the motors now. The drone falls.");

  layout->addWidget(takeoff_button_);
  layout->addWidget(eland_button_);
  layout->addWidget(kill_button_);
  layout->addStretch(1);

  connect(takeoff_button_, &QPushButton::clicked, this, &OpossumPanel::onTakeoff);
  connect(eland_button_, &QPushButton::clicked, this, &OpossumPanel::onEland);
  connect(kill_button_, &QPushButton::clicked, this, &OpossumPanel::onKill);

  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, &QTimer::timeout, this, &OpossumPanel::refresh);
}

OpossumPanel::~OpossumPanel()
{
  // The subscription callback uses mutex_ and servo_status_: drop it first.
  servo_status_sub_.reset();
}

void OpossumPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  connectDrone();
  refresh_timer_->start(100);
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
}

void OpossumPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Drone", QString::fromStdString(drone_));
}

void OpossumPanel::connectDrone()
{
  if (!node_) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    servo_status_.clear();
    servo_status_time_.reset();
  }
  servo_status_sub_.reset();
  command_pub_.reset();
  takeoff_pub_.reset();

  const std::string d = drone_;
  try {
    // Best effort matches both reliable and best-effort publishers.
    servo_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/gcs/servo/" + d + "/status", rclcpp::SensorDataQoS(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        servo_status_ = msg->data;
        servo_status_time_ = Clock::now();
      });
    command_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/gcs/" + d + "/command", rclcpp::QoS(10));
    takeoff_pub_ = node_->create_publisher<std_msgs::msg::Empty>(
      "/gcs/servo/" + d + "/takeoff", rclcpp::QoS(10));
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(node_->get_logger(), "Opossum panel: bad drone name \"%s\": %s",
      d.c_str(), ex.what());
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

void OpossumPanel::onTakeoff()
{
  if (takeoff_pub_) {
    takeoff_pub_->publish(std_msgs::msg::Empty());
    RCLCPP_INFO(node_->get_logger(), "Opossum panel: sent takeoff + servo to %s",
      drone_.c_str());
  }
}

void OpossumPanel::onEland()
{
  sendCommand("COMMAND_ELAND", kElandRepeats);
}

void OpossumPanel::onKill()
{
  sendCommand("COMMAND_KILL", kKillRepeats);
}

void OpossumPanel::refresh()
{
  bool ready;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ready = servo_status_time_ && servo_status_ == "ready" &&
      std::chrono::duration<double>(Clock::now() - *servo_status_time_).count() <
      kServoStatusTimeout;
  }
  takeoff_button_->setEnabled(ready);
}

}  // namespace opossum_rviz

PLUGINLIB_EXPORT_CLASS(opossum_rviz::OpossumPanel, rviz_common::Panel)
