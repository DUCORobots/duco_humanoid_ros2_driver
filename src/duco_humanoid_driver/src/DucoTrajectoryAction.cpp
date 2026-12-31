#include "duco_humanoid_driver/DucoDriver.h"

#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <cmath>
#include <set>

namespace duco_humanoid_driver
{
bool DucoDriver::makeTracks(const Action::Goal & goal, unsigned mask, Tracks & tracks) const
{
    const auto & traj = goal.trajectory;
    const std::size_t count = joint_count * (mask == both_arms ? 2 : 1);
    if (!goal.multi_dof_trajectory.points.empty() || traj.joint_names.size() != count ||
        traj.points.empty())
    {
        return false;
    }
    std::set<std::string> names(traj.joint_names.begin(), traj.joint_names.end());
    if (names.size() != count) {return false;}

    std::array<std::vector<std::size_t>, 2> order;
    for (std::size_t side = 0; side < arms_.size(); ++side) {
        if (!(mask & (1u << side))) {continue;}
        for (const auto & name : arms_[side].joints) {
            const auto it = std::find(traj.joint_names.begin(), traj.joint_names.end(), name);
            if (it == traj.joint_names.end()) {return false;}
            order[side].push_back(std::distance(traj.joint_names.begin(), it));
        }
    }

    for (const auto & point : traj.points) {
        if (!validVector(point.positions, count)) {return false;}
        for (std::size_t side = 0; side < arms_.size(); ++side) {
            if (order[side].empty()) {continue;}
            auto & positions = tracks[side].emplace_back();
            positions.reserve(joint_count);
            for (const auto index : order[side]) {positions.push_back(point.positions[index]);}
        }
    }
    return true;
}

void DucoDriver::setupTrajectoryActions()
{
    // MoveIt's RViz Stop is an explicit event. Its internal timeout only cancels the Goal.
    subscriptions_.push_back(create_subscription<std_msgs::msg::String>(
        "trajectory_execution_event", 10, [this](const std_msgs::msg::String & event) {
            if (event.data != "stop") {return;}
            std::lock_guard<std::mutex> lock(motion_mutex_);
            for (auto & arm : arms_) {
                auto job = arm.owner;
                if (job && job->type == Motion::trajectory && !job->execution_done) {
                    requestStopLocked(job);
                }
            }
        }));
    const std::array<std::string, 3> names{"left_arm", "right_arm", "both_arms"};
    for (unsigned mask = 1; mask <= both_arms; ++mask) {
        action_servers_.push_back(rclcpp_action::create_server<Action>(
            this, names[mask - 1] + "_controller/follow_joint_trajectory",
            [this, mask](const auto & uuid, const auto & goal) {
                Tracks tracks;
                if (!makeTracks(*goal, mask, tracks)) {
                    RCLCPP_WARN(get_logger(), "Rejected trajectory: invalid joint names or positions");
                    return rclcpp_action::GoalResponse::REJECT;
                }
                std::lock_guard<std::mutex> lock(motion_mutex_);
                auto job = reserveMotion(mask, Motion::trajectory);
                if (!job) {
                    RCLCPP_WARN(get_logger(),
                        "Rejected trajectory: arm not enabled, busy or stop unconfirmed");
                    return rclcpp_action::GoalResponse::REJECT;
                }
                action_jobs_.emplace(uuid, job);
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [this](const std::shared_ptr<GoalHandle> handle) {
                std::lock_guard<std::mutex> lock(motion_mutex_);
                const auto it = action_jobs_.find(handle->get_goal_id());
                if (it == action_jobs_.end() || !it->second->goal) {
                    return rclcpp_action::CancelResponse::REJECT;
                }
                it->second->cancel_requested = true;
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<GoalHandle> handle) {
                std::shared_ptr<Job> job;
                {
                    std::lock_guard<std::mutex> lock(motion_mutex_);
                    job = action_jobs_.at(handle->get_goal_id());
                    job->goal = handle;
                }
                runBackground([this, handle, job] {executeTrajectory(handle, job);});
            }));
    }
}

void DucoDriver::executeTrajectory(std::shared_ptr<GoalHandle> handle, std::shared_ptr<Job> job)
{
    Tracks tracks;
    auto result = std::make_shared<Action::Result>();
    result->error_code = Action::Result::INVALID_GOAL;
    bool start_attempted = false;
    bool tasks_finished = false;
    bool completed = false;
    std::array<int, 2> ids{rpc_error, rpc_error};
    const auto within = [this](const auto & measured, const auto & expected) {
        for (std::size_t j = 0; j < joint_count; ++j) {
            if (std::abs(measured[j] - expected[j]) > track_goal_tolerance_) {return false;}
        }
        return true;
    };

    try {
        if (!makeTracks(*handle->get_goal(), job->mask, tracks)) {
            throw std::runtime_error("Invalid trajectory");
        }
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            if (tracks[i].empty()) {continue;}
            if (!within(readPositions(i), tracks[i].front())) {
                throw std::runtime_error("Trajectory first point differs from current position of " +
                    armLabel(i));
            }
        }

        {
            std::lock_guard<std::mutex> lock(motion_mutex_);
            if (job->cancel_requested || job->stopped || shutting_down_) {
                throw std::runtime_error("Trajectory interrupted before submission");
            }
            for (std::size_t i = 0; i < tracks.size() && !job->stopped && !shutting_down_; ++i) {
                if (tracks[i].empty()) {continue;}
                if (!motionEnabled(job->mask)) {throw std::runtime_error("Arm not enabled");}
                job->staged_arms |= 1u << i;
                const int cleared = invoke(arms_[i].motion_rpc, [](Robot & robot) {
                    return robot.trackClearQueue();
                }, "trackClearQueue");
                if (cleared != DucoAPI::ST_Finished) {
                    throw std::runtime_error("trackClearQueue failed for " +
                        armLabel(i) + " (result " + std::to_string(cleared) + ")");
                }
                const int queued = invoke(arms_[i].motion_rpc, [&](Robot & robot) {
                    return robot.trackEnqueue(tracks[i], true);
                }, "trackEnqueue");
                if (queued != DucoAPI::ST_Finished) {
                    throw std::runtime_error("trackEnqueue failed for " +
                        armLabel(i) + " (result " + std::to_string(queued) + ")");
                }
            }

            for (std::size_t i = 0; i < tracks.size() && !job->stopped && !shutting_down_; ++i) {
                if (tracks[i].empty()) {continue;}
                if (!motionEnabled(job->mask)) {throw std::runtime_error("Arm not enabled");}
                start_attempted = true;
                ids[i] = invoke(arms_[i].motion_rpc, [this](Robot & robot) {
                    return robot.trackJointMotion(track_velocity_, track_acceleration_, false);
                }, "trackJointMotion");
                job->task_ids[i] = ids[i];
                if (ids[i] < 0) {
                    throw std::runtime_error("trackJointMotion failed for " + armLabel(i));
                }
                RCLCPP_INFO(get_logger(), "Track motion submitted to %s (task %d)",
                    armLabel(i).c_str(), ids[i]);
            }
        }

        const int task_result = waitForTasks(job, ids);
        if (task_result != DucoAPI::ST_Finished) {
            throw std::runtime_error("Trajectory stopped or did not finish (RC result " +
                std::to_string(task_result) + ")");
        }
        tasks_finished = true;
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            if (tracks[i].empty()) {
                continue;
            }
            if (!within(readPositions(i), tracks[i].back())) {
                result->error_code = Action::Result::GOAL_TOLERANCE_VIOLATED;
                throw std::runtime_error("Final joint tolerance exceeded for " + armLabel(i));
            }
        }
        completed = true;
    } catch (const std::exception & e) {
        result->error_string = e.what();
    }

    std::lock_guard<std::mutex> lock(motion_mutex_);
    const bool enabled = motionEnabled(job->mask);
    if (completed && !enabled) {
        result->error_string = "Arm no longer confirmed enabled at trajectory completion";
    }
    job->succeeded = completed && !job->stopped && !shutting_down_ && enabled;
    if (job->succeeded) {result->error_code = Action::Result::SUCCESSFUL;}
    if (!job->succeeded && !tasks_finished && (start_attempted || job->staged_arms)) {
        requestStopLocked(job);
    }
    job->result = result;
    job->execution_done = true;
}
}  // namespace duco_humanoid_driver
