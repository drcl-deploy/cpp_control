#include "cpp_control/tasks/keyframe/g1.hpp"

#include <algorithm>
#include <cmath>

#include "common/g1/joint_orders.hpp"

namespace cpp_control
{

G1KeyframePDNode::G1KeyframePDNode(const std::string& node_name) : G1Node(node_name)
{
    init();
    interp_time_ = static_cast<float>(this->declare_parameter("interp_time", 3.0));
    const auto topic = this->declare_parameter("target_topic", std::string("/keyframe/target"));
    target_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        topic, rclcpp::QoS(1),
        [this](sensor_msgs::msg::JointState::SharedPtr m) { on_target(*m); });
    RCLCPP_INFO(this->get_logger(), "keyframe PD: waiting for a keyframe on %s (interp %.1fs)",
                topic.c_str(), interp_time_);
}

// ── Keyframe in: all 29 joints, by name, or nothing ───────────

void G1KeyframePDNode::on_target(const sensor_msgs::msg::JointState& msg)
{
    const auto reject = [&](const char* why) {
        RCLCPP_WARN(this->get_logger(), "keyframe rejected: %s", why);
    };
    if (msg.name.size() != g1::MJ_JOINTS.size() || msg.position.size() != msg.name.size())
        return reject("need exactly 29 named positions");

    std::vector<float> q(g1::NUM_JOINTS, NAN);
    for (size_t k = 0; k < msg.name.size(); ++k)
    {
        const auto it = std::find(g1::MJ_JOINTS.begin(), g1::MJ_JOINTS.end(), msg.name[k]);
        if (it == g1::MJ_JOINTS.end())
            return reject("unknown joint name");
        q[it - g1::MJ_JOINTS.begin()] = static_cast<float>(msg.position[k]);
    }
    if (std::any_of(q.begin(), q.end(), [](float v) { return !std::isfinite(v); }))
        return reject("duplicate name or non-finite position");

    staged_ = std::move(q);
    RCLCPP_INFO(this->get_logger(), "keyframe staged -> press A to move");
}

// ── A: arm the ramp from where the robot IS to the staged keyframe ──

bool G1KeyframePDNode::allow_policy_entry()
{
    if (staged_.empty())
    {
        RCLCPP_WARN(this->get_logger(), "A refused: no keyframe staged");
        return false;
    }
    from_ = robot_state_.joint_positions;
    to_ = staged_;
    t_ = 0.0f;
    RCLCPP_INFO(this->get_logger(), "-> keyframe PD (%.1fs ramp)", interp_time_);
    return true;
}

RobotCommand G1KeyframePDNode::policy_control()
{
    if (to_.size() != static_cast<size_t>(num_motors()))  // POLICY entered without A: nothing armed
        return damping_control();
    const float s = std::clamp(t_ / std::max(interp_time_, 1e-3f), 0.0f, 1.0f);
    const float w = s * s * (3.0f - 2.0f * s);  // smoothstep: zero velocity at both ends
    t_ += config_ ? static_cast<float>(config_->control_dt) : 0.02f;

    RobotCommand cmd;
    cmd.motor_commands.resize(num_motors());
    for (int i = 0; i < num_motors(); ++i)
    {
        auto& mc = cmd.motor_commands[i];
        mc.q = from_[i] + w * (to_[i] - from_[i]);
        mc.kp = kps_[i];
        mc.kd = kds_[i];
    }
    return cmd;
}

}  // namespace cpp_control

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<cpp_control::G1KeyframePDNode>());
    rclcpp::shutdown();
    return 0;
}
