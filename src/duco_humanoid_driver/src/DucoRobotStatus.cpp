#include "duco_humanoid_driver/DucoDriver.h"

#include <algorithm>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace duco_humanoid_driver
{
namespace
{
std::string formatRawStatus(const DucoAPI::RobotStatus & status)
{
    std::ostringstream out;
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    const auto append = [&](const char * name, const auto & values) {
        out << "\n  " << name << " (" << values.size() << ")=[";
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (i) {out << ", ";}
            out << values[i];
        }
        out << ']';
    };
    append("actual_joint_pos", status.actual_joint_pos);
    append("actual_joint_vel", status.actual_joint_vel);
    append("actual_joint_acc", status.actual_joint_acc);
    append("actual_joint_torq", status.actual_joint_torq);
    append("actual_joint_temp", status.actual_joint_temp);
    append("actual_joint_current", status.actual_joint_current);
    append("auxiliary_joint_vel", status.auxiliary_joint_vel);
    append("auxiliary_joint_acc", status.auxiliary_joint_acc);
    append("auxiliary_joint_torq", status.auxiliary_joint_torq);
    append("target_joint_pos", status.target_joint_pos);
    append("target_joint_vel", status.target_joint_vel);
    append("target_joint_acc", status.target_joint_acc);
    append("target_joint_torq", status.target_joint_torq);
    append("servo_errid", status.servo_errid);
    append("servo_statusword", status.servo_statusword);
    append("actual_tcp_pose", status.actual_tcp_pose);
    append("actual_tcp_vel", status.actual_tcp_vel);
    append("actual_tcp_acc", status.actual_tcp_acc);
    append("target_tcp_pose", status.target_tcp_pose);
    append("target_tcp_vel", status.target_tcp_vel);
    append("target_tcp_acc", status.target_tcp_acc);
    return out.str();
}
}  // namespace

std::vector<double> DucoDriver::readPositions(std::size_t side)
{
    std::vector<double> positions;
    arms_[side].status_rpc.call([&](Robot & robot) {robot.get_target_joints_position(positions);});
    if (!validVector(positions, joint_count)) {
        throw std::runtime_error("expected seven finite joint positions");
    }
    return positions;
}

void DucoDriver::publishJointState(std::size_t side)
{
    try {
        sensor_msgs::msg::JointState msg;
        msg.position = readPositions(side);
        msg.header.stamp = now();
        msg.name = arms_[side].joints;
        joint_state_pub_->publish(msg);
    } catch (const std::exception & e) {
        auto & last_warning = arms_[side].last_joint_state_warning;
        const auto now_steady = Clock::now();
        if (last_warning == Clock::time_point{} || now_steady - last_warning >= std::chrono::seconds(5)) {
            last_warning = now_steady;
            RCLCPP_WARN(get_logger(), "Joint state unavailable for %s: %s", armLabel(side).c_str(), e.what());
        }
    }
}

void DucoDriver::handleExternalDisable(std::size_t side, int state)
{
    std::lock_guard<std::mutex> lock(motion_mutex_);
    auto job = arms_[side].owner;
    if (!job) {return;}

    if (!job->disabled_arm) {
        job->disabled_arm = side;
        RCLCPP_WARN(get_logger(), "%s lost enable (RC state %d); stopping active motion",
            armLabel(side).c_str(), state);
    }
    requestStopLocked(job);
}

void DucoDriver::pollRobotState(std::size_t side)
{
    auto & arm = arms_[side];
    std::vector<int8_t> state;
    try {
        arm.status_rpc.call([&](Robot & robot) {robot.get_robot_state(state);});
        if (state.size() < 4) {
            throw std::runtime_error("get_robot_state expected at least 4 entries, got " +
                std::to_string(state.size()));
        }
    } catch (const std::exception & e) {
        // Unknown state blocks new motion but is not a confirmed RC disable transition.
        arm.motion_enabled = false;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Robot mode unavailable for %s: %s", armLabel(side).c_str(), e.what());
        return;
    }

    const bool enabled = state[0] == DucoAPI::SR_Enable;
    const bool lost_enable = arm.last_reported_enabled && !enabled;
    arm.last_reported_enabled = enabled;
    arm.motion_enabled = enabled;
    if (lost_enable) {handleExternalDisable(side, state[0]);}

    try {
        duco_msg::msg::HumanoidRobotState msg;
        msg.header.stamp = now();
        std::copy(arm.joints.begin(), arm.joints.end(), msg.joint_names.begin());
        msg.robot_state = state[0];

        DucoAPI::RobotStatus status;
        arm.status_rpc.call([&](Robot & robot) {robot.get_robot_status(status);});

        if (dump_robot_status_) {
            const auto now_steady = Clock::now();
            if (arm.last_status_dump == Clock::time_point{} ||
                now_steady - arm.last_status_dump >= std::chrono::seconds(5))
            {
                arm.last_status_dump = now_steady;
                RCLCPP_INFO(get_logger(), "Raw get_robot_status for %s:%s",
                    armLabel(side).c_str(), formatRawStatus(status).c_str());
            }
        }
        arm.status_rpc.call([&](Robot & robot) {
            msg.collision = robot.get_collision_state();
            if (msg.collision) {msg.collision_joint.push_back(robot.get_collision_num());}
        });

        std::string missing;
        const auto copy_valid = [&](auto & to, auto & from, std::size_t size, const char * field) {
            if constexpr (std::is_same_v<std::decay_t<decltype(from)>, std::vector<double>>) {
                if (validVector(from, size)) {
                    to = std::move(from);
                    return;
                }
            } else {
                if (from.size() == size) {
                    to = std::move(from);
                    return;
                }
            }
            if (!missing.empty()) {missing += ", ";}
            missing += field;
            missing += " (" + std::to_string(from.size()) + "/" + std::to_string(size) + ")";
        };
        copy_valid(msg.joint_actual_position, status.actual_joint_pos, joint_count, "actual_joint_pos");
        copy_valid(msg.joint_actual_velocity, status.actual_joint_vel, joint_count, "actual_joint_vel");
        copy_valid(msg.joint_actual_acceleration, status.actual_joint_acc, joint_count, "actual_joint_acc");
        copy_valid(msg.joint_actual_torque, status.actual_joint_torq, joint_count, "actual_joint_torq");
        copy_valid(msg.joint_actual_current, status.actual_joint_current, joint_count, "actual_joint_current");
        copy_valid(msg.joint_temperature, status.actual_joint_temp, joint_count, "actual_joint_temp");
        copy_valid(msg.joint_target_position, status.target_joint_pos, joint_count, "target_joint_pos");
        copy_valid(msg.joint_target_velocity, status.target_joint_vel, joint_count, "target_joint_vel");
        copy_valid(msg.joint_target_acceleration, status.target_joint_acc, joint_count, "target_joint_acc");
        copy_valid(msg.servo_error_ids, status.servo_errid, joint_count, "servo_errid");
        // RC telemetry appends an arm-configuration component to the six Cartesian components.
        // On R73-P/R73-S, index 6 of the pose is the J3 angle. TCP commands still take six values.
        constexpr std::size_t tcp_size = 7;
        copy_valid(msg.tcp_actual_pose, status.actual_tcp_pose, tcp_size, "actual_tcp_pose");
        copy_valid(msg.tcp_actual_velocity, status.actual_tcp_vel, tcp_size, "actual_tcp_vel");
        copy_valid(msg.tcp_actual_acceleration, status.actual_tcp_acc, tcp_size, "actual_tcp_acc");
        copy_valid(msg.tcp_target_pose, status.target_tcp_pose, tcp_size, "target_tcp_pose");
        copy_valid(msg.tcp_target_velocity, status.target_tcp_vel, tcp_size, "target_tcp_vel");
        copy_valid(msg.tcp_target_acceleration, status.target_tcp_acc, tcp_size, "target_tcp_acc");
        if (!missing.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Robot state fields unavailable for %s: %s", armLabel(side).c_str(), missing.c_str());
        }
        robot_state_pubs_[side]->publish(msg);
    } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Full robot state unavailable for %s: %s", armLabel(side).c_str(), e.what());
    }
}
}  // namespace duco_humanoid_driver
