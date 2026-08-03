#ifndef ROBOROVSKY__MULTI_PURPOSE_MPC_ROS__COMMAND_PUBLISHER_HPP_
#define ROBOROVSKY__MULTI_PURPOSE_MPC_ROS__COMMAND_PUBLISHER_HPP_

#include <multi_purpose_mpc_ros_msgs/msg/ackermann_control_boost_command.hpp>

// ROS 2
#include <rclcpp/rclcpp.hpp>

// Autoware
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>

// AWSIM turbo boost interface
#include <std_msgs/msg/float32_multi_array.hpp>

#include <atomic>
#include <mutex>
#include <unordered_set>
#include <vector>


namespace roborovsky::multi_purpose_mpc_ros
{

class BoostCommander
{
public:
    // Alias
    using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
    using AckermannControlBoostCommand = multi_purpose_mpc_ros_msgs::msg::AckermannControlBoostCommand;
    using AwsimStatus = std_msgs::msg::Float32MultiArray;

public:
    explicit BoostCommander(rclcpp::Node::SharedPtr node);
    void run();

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr command_publisher_;
    rclcpp::Subscription<AckermannControlBoostCommand>::SharedPtr command_subscriber_;
    rclcpp::Publisher<AwsimStatus>::SharedPtr awsim_cmd_publisher_;
    rclcpp::Subscription<AwsimStatus>::SharedPtr awsim_status_subscriber_;

    std::mutex command_mutex_;
    AckermannControlBoostCommand command_;
    bool command_received_ = false;

    void commandCallback(const AckermannControlBoostCommand::SharedPtr msg);
    void statusCallback(const AwsimStatus::SharedPtr msg);

    void publishAwsimBoostCommand();
    void updateBoostPulse();
    void maybeFireBoost();

    // /awsim/status fields
    std::atomic<float> session_time_{0.0f};
    std::atomic<float> lap_count_{0.0f};
    std::atomic<float> this_lap_time_{0.0f};
    std::atomic<float> section_{0.0f};
    std::atomic<float> boost_remaining_{0.0f};
    std::atomic<float> is_boosting_{0.0f};
    std::atomic<bool> status_received_{false};

    // AWSIM boost pulse state
    static constexpr int PULSE_NONE = 0;
    static constexpr int PULSE_RISE = 1;
    static constexpr int PULSE_FALL = 2;
    std::atomic<int> boost_pulse_state_{PULSE_NONE};
    std::atomic<float> awsim_boost_cmd_{0.0f};

    std::atomic<bool> start_boost_used_{false};
    std::atomic<bool> lap2_boost_used_{false};

    // Parameters
    bool use_awsim_turbo_;
    double start_lap_time_threshold_;
    double min_boost_remaining_;
    double boost_pulse_duration_sec_;
    double max_acceleration_;
    int second_boost_lap_;
    std::unordered_set<int> straight_sections_;

    // Timing
    rclcpp::Time last_fire_time_;


};


} // namespace roborovsky::multi_purpose_mpc_ros

#endif
