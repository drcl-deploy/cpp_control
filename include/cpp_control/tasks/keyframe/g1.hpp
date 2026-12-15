#pragma once

#include <sensor_msgs/msg/joint_state.hpp>

#include "cpp_control/robots/g1.hpp"

namespace cpp_control
{

/// Level 2: joint-PD to a keyframe pushed on `target_topic` (JointState, all 29 G1 joints by name).
/// A smoothsteps from the measured pose to the staged keyframe over `interp_time`, then holds. Usage: readme.md
class G1KeyframePDNode : public G1Node
{
public:
    explicit G1KeyframePDNode(const std::string& node_name = "g1_keyframe_pd_node");

protected:
    RobotCommand policy_control() override;
    bool allow_policy_entry() override;

private:
    void on_target(const sensor_msgs::msg::JointState& msg);

    std::vector<float> staged_, from_, to_;  // MJ (motor) order
    float interp_time_ = 3.0f;
    float t_ = 0.0f;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr target_sub_;
};

}  // namespace cpp_control
