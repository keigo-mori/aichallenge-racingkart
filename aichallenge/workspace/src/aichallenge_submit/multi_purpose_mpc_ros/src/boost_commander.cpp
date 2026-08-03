#include "multi_purpose_mpc_ros/boost_commander.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>

namespace roborovsky::multi_purpose_mpc_ros
{

// Public methods

BoostCommander::BoostCommander(rclcpp::Node::SharedPtr node)
: node_(node)
{
  // Parameters
  node_->declare_parameter("boost_use_awsim_turbo", true);
  node_->declare_parameter("boost_start_lap_time_threshold", 3.0);
  node_->declare_parameter("boost_min_remaining", 0.5);
  node_->declare_parameter("boost_pulse_duration_sec", 0.5);
  node_->declare_parameter("boost_max_acceleration", 1.0);
  node_->declare_parameter("boost_second_lap", 2);

  node_->get_parameter("boost_use_awsim_turbo", use_awsim_turbo_);
  node_->get_parameter("boost_start_lap_time_threshold", start_lap_time_threshold_);
  node_->get_parameter("boost_min_remaining", min_boost_remaining_);
  node_->get_parameter("boost_pulse_duration_sec", boost_pulse_duration_sec_);
  node_->get_parameter("boost_max_acceleration", max_acceleration_);
  node_->get_parameter("boost_second_lap", second_boost_lap_);
  last_fire_time_ = node_->now();

  // Accept integer array parameter from launch (declared as integer_array).
  node_->declare_parameter("boost_straight_sections", std::vector<int64_t>{0});
  std::vector<int64_t> straight_sections_param;
  node_->get_parameter("boost_straight_sections", straight_sections_param);
  for (const auto s : straight_sections_param) {
    straight_sections_.insert(static_cast<int>(s));
  }

  // Initialize command
  command_.boost_mode = false;
  command_.command.lateral.steering_tire_angle = 0.0;
  command_.command.longitudinal.speed = 0.0;
  command_.command.longitudinal.acceleration = 0.0;

  // Publishers / Subscribers
  // BoostCommander outputs the final control command to the vehicle interface.
  command_publisher_ = node_->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);
  // Subscribe to MPC's AckermannControlBoostCommand on /boost_commander/command.
  command_subscriber_ = node_->create_subscription<AckermannControlBoostCommand>(
    "/boost_commander/command",
    10,
    std::bind(&BoostCommander::commandCallback, this, std::placeholders::_1)
  );

  awsim_cmd_publisher_ = node_->create_publisher<AwsimStatus>("/awsim/cmd", 10);
  awsim_status_subscriber_ = node_->create_subscription<AwsimStatus>(
    "/awsim/status",
    10,
    std::bind(&BoostCommander::statusCallback, this, std::placeholders::_1)
  );
}

void BoostCommander::run()
{
  rclcpp::Rate high_rate(1700);
  rclcpp::Rate low_rate(50);

  while (rclcpp::ok())
  {
    if (!command_received_)
    {
      low_rate.sleep();
      continue;
    }

    // Decide whether to fire AWSIM turbo boost
    maybeFireBoost();

    // Publish AWSIM boost command (1.0 -> 0.0 pulse when triggered)
    publishAwsimBoostCommand();

    // Forward the MPC control command (clip acceleration during active boost)
    AckermannControlCommand out;
    bool boost_mode = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (command_received_) {
        out = command_.command;
        boost_mode = command_.boost_mode;
      }
    }
    if (boost_mode || boost_pulse_state_.load() != PULSE_NONE) {
      if (out.longitudinal.acceleration > max_acceleration_) {
        out.longitudinal.acceleration = max_acceleration_;
      }
    }
    out.stamp = node_->now();
    out.longitudinal.stamp = out.stamp;
    out.lateral.stamp = out.stamp;
    command_publisher_->publish(out);

    // Advance the boost pulse state machine for the next loop
    updateBoostPulse();

    if (boost_mode)
    {
      high_rate.sleep();
    }
    else
    {
      low_rate.sleep();
    }
  }
}

// Private methods

void BoostCommander::commandCallback(const AckermannControlBoostCommand::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_received_ = true;
  command_ = *msg;
}

void BoostCommander::statusCallback(const AwsimStatus::SharedPtr msg)
{
  if (msg->data.size() < 7) {
    return;
  }

  session_time_ = msg->data[0];
  lap_count_ = msg->data[1];
  this_lap_time_ = msg->data[2];
  section_ = msg->data[3];
  // index 4 is timeScale
  boost_remaining_ = msg->data[5];
  is_boosting_ = msg->data[6];

  status_received_ = true;

  RCLCPP_INFO_THROTTLE(
    node_->get_logger(), *node_->get_clock(), 1000,
    "/awsim/status: lap=%.0f lap_time=%.2f section=%.0f remaining=%.1f is_boosting=%.1f",
    lap_count_.load(), this_lap_time_.load(), section_.load(),
    boost_remaining_.load(), is_boosting_.load());
}

void BoostCommander::publishAwsimBoostCommand()
{
  const float value = awsim_boost_cmd_.load();
  AwsimStatus msg;
  msg.data.push_back(value);
  awsim_cmd_publisher_->publish(msg);
  RCLCPP_DEBUG(
    node_->get_logger(),
    "Published /awsim/cmd boost_command=%.1f", value);
}

void BoostCommander::updateBoostPulse()
{
  const int state = boost_pulse_state_.load();

  if (state == PULSE_RISE) {
    // Keep publishing 1.0 for the configured duration, then fall back to 0.0
    const double elapsed = (node_->now() - last_fire_time_).seconds();
    if (elapsed >= boost_pulse_duration_sec_) {
      awsim_boost_cmd_ = 0.0f;
      boost_pulse_state_ = PULSE_FALL;
    }
  } else if (state == PULSE_FALL) {
    // Keep 0.0 and finish the pulse
    awsim_boost_cmd_ = 0.0f;
    boost_pulse_state_ = PULSE_NONE;
  }
}

void BoostCommander::maybeFireBoost()
{
  if (!use_awsim_turbo_) {
    return;
  }

  if (!status_received_.load()) {
    return;
  }

  // Do not start a new pulse while the previous one is still being emitted
  if (boost_pulse_state_.load() != PULSE_NONE) {
    return;
  }

  // Avoid firing when no boost charges remain or while already boosting
  const float remaining = boost_remaining_.load();
  if (remaining < min_boost_remaining_) {
    return;
  }
  if (is_boosting_.load() > 0.5f) {
    return;
  }

  const int lap = static_cast<int>(std::round(lap_count_.load()));
  const float lap_time = this_lap_time_.load();
  const int section = static_cast<int>(std::round(section_.load()));

  RCLCPP_DEBUG(
    node_->get_logger(),
    "maybeFireBoost: lap=%d lap_time=%.2f section=%d remaining=%.1f is_boosting=%.1f",
    lap, lap_time, section, remaining, is_boosting_.load());

  // 1st boost: immediately after the start (lap 0, on a straight section, within time window)
  if (!start_boost_used_.load() && lap == 0 &&
      lap_time < start_lap_time_threshold_ && straight_sections_.count(section) > 0)
  {
    RCLCPP_INFO(
      node_->get_logger(),
      "Fire start boost (lap=%d, lap_time=%.2f, section=%d, remaining=%.1f)",
      lap, lap_time, section, remaining);

    awsim_boost_cmd_ = 1.0f;
    boost_pulse_state_ = PULSE_RISE;
    last_fire_time_ = node_->now();
    start_boost_used_ = true;
    return;
  }

  // Close the start-boost window once the time threshold has passed
  if (!start_boost_used_.load() && lap == 0 && lap_time >= start_lap_time_threshold_) {
    RCLCPP_INFO(
      node_->get_logger(),
      "Start boost window closed (lap_time=%.2f)",
      lap_time);
    start_boost_used_ = true;
  }

  // 2nd boost: on a configured straight section during the configured lap
  if (!lap2_boost_used_.load() && lap == second_boost_lap_ && straight_sections_.count(section) > 0) {
    RCLCPP_INFO(
      node_->get_logger(),
      "Fire 2nd-lap boost (lap=%d, section=%d, remaining=%.1f)",
      lap, section, remaining);

    awsim_boost_cmd_ = 1.0f;
    boost_pulse_state_ = PULSE_RISE;
    last_fire_time_ = node_->now();
    lap2_boost_used_ = true;
  }
}

} // namespace roborovsky::multi_purpose_mpc_ros
