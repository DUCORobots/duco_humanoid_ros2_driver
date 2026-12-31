#include "duco_humanoid_driver/DucoDriver.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <system_error>
#include <thread>

namespace duco_humanoid_driver
{
using namespace std::chrono_literals;

void DucoDriver::Connection::configure(const std::string & ip, unsigned port)
{
    robot = std::make_unique<Robot>(ip, port);
}

void DucoDriver::Connection::call(const std::function<void(Robot &)> & operation)
{
    std::lock_guard<std::mutex> lock(mutex);
    try {
        if (!connected) {
            if (robot->open() != 0) {
                throw std::runtime_error("could not open RPC connection");
            }
            connected = true;
        }
        operation(*robot);
    } catch (...) {
        connected = false;
        try {
            robot->close();
        } catch (...) {}
        throw;
    }
}

DucoDriver::DucoDriver() : Node("DucoDriver")
{
    std::set<std::string> all_joints;
    for (std::size_t i = 0; i < arms_.size(); ++i) {
        const std::string side = i == 0 ? "left" : "right";
        const auto prefix = side + "_arm_";
        const auto ip = declare_parameter(prefix + "ip", std::string{});
        const auto port = declare_parameter(prefix + "port", i == 0 ? 7003 : 7004);
        if (ip.empty() || port <= 0 || port > 65535) {
            throw std::invalid_argument("Invalid " + side + " arm RPC endpoint");
        }
        auto & arm = arms_[i];
        std::vector<std::string> defaults;
        for (std::size_t j = 1; j <= joint_count; ++j) {
            defaults.push_back(prefix + "joint_" + std::to_string(j));
        }
        arm.joints = declare_parameter(prefix + "joints", defaults);
        if (arm.joints.size() != joint_count) {
            throw std::invalid_argument(side + " arm requires seven joint names in RPC order");
        }
        for (const auto & name : arm.joints) {
            if (name.empty() || !all_joints.insert(name).second) {
                throw std::invalid_argument("Empty or duplicated arm joint name: " + name);
            }
        }
        arm.status_rpc.configure(ip, port);
        arm.motion_rpc.configure(ip, port);
        arm.control_rpc.configure(ip, port);
        arm.stop_rpc = std::make_shared<Connection>();
        arm.stop_rpc->configure(ip, port);
    }
    const auto domain = declare_parameter("arm_domain", 1);
    const auto servo_period = declare_parameter("servo_send_period_ms", 8);
    const auto watchdog = declare_parameter("servo_watchdog_timeout_ms", 100);
    const auto old_stop_threshold = declare_parameter("stop_confirmation_timeout_ms", 2000);
    const auto stop_warning = declare_parameter("stop_confirmation_warning_ms", old_stop_threshold);
    track_velocity_ = declare_parameter("track_velocity", 1.5);
    track_acceleration_ = declare_parameter("track_acceleration", 1.0);
    track_goal_tolerance_ = declare_parameter("track_goal_tolerance", 0.02);
    task_timeout_ = declare_parameter("task_timeout_s", 120.0);
    dump_robot_status_ = declare_parameter("dump_robot_status", false);
    const auto positive = [](double v) {return std::isfinite(v) && v > 0.0;};
    if (domain < 1 || servo_period <= 0 || watchdog <= servo_period || stop_warning <= 0 ||
        !positive(track_velocity_) || !positive(track_acceleration_) ||
        !positive(track_goal_tolerance_) || !positive(task_timeout_))
    {
        throw std::invalid_argument("Invalid motion, Servo timing or arm_domain parameter");
    }
    interface_prefix_ = "/duco_robot_" + std::to_string(domain);
    servo_watchdog_ = std::chrono::milliseconds(watchdog);
    stop_warning_after_ = std::chrono::milliseconds(stop_warning);

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 300);
    const auto make_timer_group = [this] {
        groups_.push_back(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
        return groups_.back();
    };
    servo_timer_ = create_wall_timer(std::chrono::milliseconds(servo_period),
        [this] {processServo();}, make_timer_group());
    jobs_timer_ = create_wall_timer(20ms, [this] {
        processMotion();
        flushStopReplies();
        std::lock_guard<std::mutex> lock(jobs_mutex_);
        jobs_.erase(std::remove_if(jobs_.begin(), jobs_.end(), [](auto & job) {
            return job.wait_for(0ms) == std::future_status::ready;
        }), jobs_.end());
    }, make_timer_group());
    for (std::size_t side = 0; side < arms_.size(); ++side) {
        // A slow position query on one arm must not delay scheduling the other arm.
        joint_state_timers_[side] = create_wall_timer(
            20ms, [this, side] {publishJointState(side);}, make_timer_group());
        const char * name = side == 0 ? "/left_arm" : "/right_arm";
        robot_state_pubs_[side] = create_publisher<duco_msg::msg::HumanoidRobotState>(
            interface_prefix_ + name + "/robot_state", 10);
        robot_state_timers_[side] = create_wall_timer(
            100ms, [this, side] {pollRobotState(side);}, make_timer_group());
    }
    setupTrajectoryActions();
    setupControlInterfaces();
}

DucoDriver::~DucoDriver()
{
    shutting_down_ = true;
    Stops stops;
    {
        std::lock_guard<std::mutex> lock(motion_mutex_);
        for (auto & arm : arms_) {
            if (arm.owner) {
                requestStopLocked(arm.owner);
            }
        }
        for (std::size_t side = 0; side < arms_.size(); ++side) {
            stops[side] = arms_[side].stop_attempt;
        }
    }
    waitForStopCleanup(stops);
    stop_workers_exit_->store(true);
    for (auto & job : jobs_) {job.wait();}
}

unsigned DucoDriver::armMask(int index)
{
    return index == 0 || index == 1 ? 1u << index : 0u;
}

std::string DucoDriver::armLabel(int index)
{
    if (index == 0) {return "left arm (arm_num=0)";}
    if (index == 1) {return "right arm (arm_num=1)";}
    return "unknown arm (arm_num=" + std::to_string(index) + ")";
}

bool DucoDriver::validVector(const std::vector<double> & values, std::size_t length)
{
    return values.size() == length &&
           std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
}

bool DucoDriver::motionEnabled(unsigned mask) const
{
    for (std::size_t i = 0; i < arms_.size(); ++i) {
        if ((mask & (1u << i)) && !arms_[i].motion_enabled) {return false;}
    }
    return true;
}

bool DucoDriver::stopInterlockLocked() const
{
    return std::any_of(arms_.begin(), arms_.end(), [](const auto & arm) {
        return arm.stop_unconfirmed;
    });
}

std::shared_ptr<DucoDriver::Job> DucoDriver::reserveMotion(unsigned mask, Motion type)
{
    if (!mask || shutting_down_ || stopInterlockLocked() || !motionEnabled(mask)) {return nullptr;}
    for (std::size_t i = 0; i < arms_.size(); ++i) {
        if ((mask & (1u << i)) && arms_[i].owner) {
            return nullptr;
        }
    }
    auto job = std::make_shared<Job>(mask, type);
    for (std::size_t i = 0; i < arms_.size(); ++i) {
        if (mask & (1u << i)) {arms_[i].owner = job;}
    }
    return job;
}

void DucoDriver::releaseMotion(const std::shared_ptr<Job> & job)
{
    for (auto & arm : arms_) {
        if (arm.owner != job) {continue;}
        arm.pending_servo = {};
        arm.servo_mode.reset();
        arm.owner.reset();
    }
}

int DucoDriver::invoke(Connection & connection, const Command & command, const char * operation)
{
    try {
        int result = rpc_error;
        connection.call([&](Robot & robot) {result = command(robot);});
        return result;
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "%s: %s", operation, e.what());
        return rpc_error;
    }
}

std::shared_ptr<DucoDriver::StopAttempt> DucoDriver::requestArmStopLocked(
    std::size_t side, bool block)
{
    auto & arm = arms_[side];
    if (arm.stop_attempt && !arm.stop_attempt->reported) {
        return arm.stop_attempt;
    }
    arm.stop_unconfirmed = true;
    auto attempt = std::make_shared<StopAttempt>(block);
    attempt->warn_at = Clock::now() + stop_warning_after_;
    std::promise<int> submission;
    if (!block) {attempt->submission = submission.get_future().share();}
    // A stuck SDK call cannot be interrupted by this API. One worker per arm at most;
    // it owns its connection and never depends on the node or on motion_mutex_.
    std::packaged_task<int()> work([connection = arm.stop_rpc, exit = stop_workers_exit_, block,
        old_id = arm.unconfirmed_task_id, clear_track = arm.clear_track_after_stop,
        submission = std::move(submission)]() mutable {
        const auto call = [&](const Command & command) {
            int value = rpc_error;
            connection->call([&](Robot & robot) {
                if (!exit->load()) {value = command(robot);}
            });
            return value;
        };
        const auto state = [&](int id) {
            return call([id](Robot & robot) {return robot.get_noneblock_taskstate(id);});
        };
        const auto confirmed = [](int code) {
            return code == DucoAPI::ST_Finished || code == DucoAPI::ST_Stopped;
        };
        const auto pending = [](int code) {
            return code == DucoAPI::ST_Idle || code == DucoAPI::ST_Running ||
                   code == DucoAPI::ST_Paused;
        };
        int stop_reply = rpc_error;
        try {
            stop_reply = call([block](Robot & robot) {return robot.stop(block);});
        } catch (const std::exception &) {}
        if (!block) {submission.set_value(stop_reply);}
        if (stop_reply < 0 || (block && !confirmed(stop_reply))) {return stop_reply;}

        try {
            while (!exit->load()) {
                // A blocking SDK call already returned the Stop result, not a task ID.
                const int stop_state = block ? stop_reply : state(stop_reply);
                if (confirmed(stop_state)) {
                    const int old_state = old_id >= 0 ? state(old_id) : DucoAPI::ST_Stopped;
                    if (confirmed(old_state) || old_state == DucoAPI::ST_Error) {
                        if (!clear_track || call([](Robot & robot) {
                                return robot.trackClearQueue();
                            }) == DucoAPI::ST_Finished)
                        {
                            return static_cast<int>(DucoAPI::ST_Finished);
                        }
                        return rpc_error;
                    }
                    if (!pending(old_state)) {return rpc_error;}
                } else if (!pending(stop_state)) {
                    return stop_state;
                }
                std::this_thread::sleep_for(20ms);
            }
        } catch (const std::exception &) {
            return rpc_error;
        }
        return rpc_error;
    });
    attempt->result = work.get_future().share();
    arm.stop_attempt = attempt;
    try {
        std::thread(std::move(work)).detach();
        RCLCPP_INFO(get_logger(), "%s: started RC Stop (block=%s)",
            armLabel(side).c_str(), block ? "true" : "false");
    } catch (const std::system_error & e) {
        RCLCPP_ERROR(get_logger(), "Could not start Stop worker for %s: %s",
            armLabel(side).c_str(), e.what());
    }
    return attempt;
}

void DucoDriver::requestStopLocked(const std::shared_ptr<Job> & job)
{
    if (!job->stopped) {requestCoordinatedStopLocked(job->mask);}
}

DucoDriver::Stops DucoDriver::requestCoordinatedStopLocked(unsigned mask, bool block)
{
    // Both arms share a workspace. Stop active jobs on either arm, but do
    // not send an extra Stop to an idle peer. An unconfirmed side stays gated.
    unsigned involved = mask;
    for (std::size_t side = 0; side < arms_.size(); ++side) {
        const auto & arm = arms_[side];
        if (arm.owner && !arm.owner->stopped && !arm.owner->execution_done) {
            involved |= arm.owner->mask;
        }
        if (arm.stop_unconfirmed) {involved |= 1u << side;}
    }
    std::array<std::shared_ptr<Job>, 2> interrupted;
    Stops stops;
    for (std::size_t side = 0; side < arms_.size(); ++side) {
        if (!(involved & (1u << side))) {continue;}
        auto & arm = arms_[side];
        arm.pending_servo = {};
        if (auto job = arm.owner; job && !job->stopped && !job->execution_done) {
            interrupted[side] = job;
            arm.unconfirmed_task_id = job->task_ids[side];
            arm.clear_track_after_stop = job->staged_arms & (1u << side);
        }
        stops[side] = requestArmStopLocked(side, block);
    }
    for (const auto & job : interrupted) {
        if (!job) {continue;}
        job->stopped = true;
        if (job->type == Motion::servo) {job->execution_done = true;}
        job->stops = stops;
    }
    return stops;
}

std::optional<int> DucoDriver::stopResult(const Stops & stops, bool wait_for_all)
{
    int result = DucoAPI::ST_Finished;
    bool pending = false;
    for (const auto & attempt : stops) {
        if (!attempt) {continue;}
        int value = rpc_error;
        if (attempt->result.wait_for(0ms) == std::future_status::ready) {
            try {value = attempt->result.get();} catch (const std::future_error &) {}
        } else {
            pending = true;
            continue;
        }
        if (value != DucoAPI::ST_Finished) {result = value;}
    }
    if (pending && (wait_for_all || result == DucoAPI::ST_Finished)) {return std::nullopt;}
    return result;
}

int DucoDriver::waitForStopCleanup(const Stops & stops)
{
    // Bound only Move failure cleanup and destruction. Neither is the
    // explicit Stop request's confirmation policy or a motion release signal.
    const auto deadline = Clock::now() + 2s;
    for (const auto & attempt : stops) {
        if (attempt) {attempt->result.wait_until(deadline);}
    }
    return stopResult(stops).value_or(rpc_error);
}

void DucoDriver::processMotion()
{
    std::lock_guard<std::mutex> lock(motion_mutex_);
    for (std::size_t side = 0; side < arms_.size(); ++side) {
        auto & arm = arms_[side];
        auto & attempt = arm.stop_attempt;
        if (!attempt || attempt->reported) {continue;}
        if (const auto result = stopResult(Stops{attempt, nullptr})) {
            attempt->reported = true;
            arm.stop_unconfirmed = *result != DucoAPI::ST_Finished;
            if (arm.stop_unconfirmed) {
                RCLCPP_ERROR(get_logger(),
                    "Stop not confirmed for %s (%d); new motion remains blocked on both arms",
                    armLabel(side).c_str(), *result);
            } else {
                arm.unconfirmed_task_id = rpc_error;
                arm.clear_track_after_stop = false;
                RCLCPP_INFO(get_logger(), "Stop confirmed for %s", armLabel(side).c_str());
            }
        } else if (!attempt->warned && Clock::now() >= attempt->warn_at) {
            attempt->warned = true;
            RCLCPP_WARN(get_logger(),
                "Stop still unconfirmed for %s after %lld ms; continuing to wait",
                armLabel(side).c_str(), static_cast<long long>(stop_warning_after_.count()));
        }
    }
    for (auto it = action_jobs_.begin(); it != action_jobs_.end();) {
        auto & job = it->second;
        const auto stopped = job->stopped ? stopResult(job->stops) : std::optional<int>{};
        if (job->goal && rclcpp::ok()) {
            if (job->cancel_requested && job->goal->is_canceling()) {
                auto result = std::make_shared<Action::Result>();
                result->error_code = Action::Result::INVALID_GOAL;
                result->error_string = job->stopped ? "Action canceled; RC Stop requested separately" :
                    "Action canceled; already submitted RC motion is not stopped by Cancel";
                job->goal->canceled(result);
                job->goal.reset();
            } else if (!job->cancel_requested && (stopped || (job->execution_done && !job->stopped))) {
                auto result = job->result ? job->result : std::make_shared<Action::Result>();
                if (stopped) {
                    result->error_code = Action::Result::INVALID_GOAL;
                    result->error_string = job->disabled_arm ?
                        armLabel(*job->disabled_arm) + " lost enable" :
                        (result->error_string.empty() ? "Trajectory interrupted" : result->error_string);
                    result->error_string += *stopped == DucoAPI::ST_Finished ?
                        "; RC Stop confirmed" : "; RC Stop not confirmed";
                }
                if (!stopped && job->succeeded) {job->goal->succeed(result);}
                else {job->goal->abort(result);}
                job->goal.reset();
            }
        }
        if (!job->goal && job->execution_done && (!job->stopped || stopped)) {
            it = action_jobs_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto & arm : arms_) {
        auto job = arm.owner;
        if (job && job->execution_done && (!job->stopped || stopResult(job->stops))) {
            releaseMotion(job);
        }
    }
}

void DucoDriver::flushStopReplies()
{
    std::vector<std::pair<std::function<void(int)>, int>> ready;
    {
        std::lock_guard<std::mutex> lock(motion_mutex_);
        for (auto it = stop_replies_.begin(); it != stop_replies_.end();) {
            std::optional<int> result;
            if (it->submission_side) {
                const auto & submitted = it->stops[*it->submission_side]->submission;
                if (submitted.wait_for(0ms) == std::future_status::ready) {
                    try {result = submitted.get();} catch (const std::future_error &) {
                        result = rpc_error;
                    }
                    if (it->reused && *result >= 0) {
                        RCLCPP_INFO(get_logger(),
                            "%s: nonblocking Stop already in progress; reusing RC task ID %d without resending",
                            armLabel(*it->submission_side).c_str(), *result);
                    }
                }
            } else {
                result = stopResult(it->stops, false);
                // Do not send a successful reply before applying the result to the motion gate.
                if (result == DucoAPI::ST_Finished &&
                    !std::all_of(it->stops.begin(), it->stops.end(),
                        [](const auto & attempt) {return !attempt || attempt->reported;}))
                {
                    result.reset();
                }
            }
            if (result) {
                ready.emplace_back(std::move(it->send), *result);
                it = stop_replies_.erase(it);
            } else {
                ++it;
            }
        }
    }
    for (const auto & reply : ready) {reply.first(reply.second);}
}

int DucoDriver::taskState(std::size_t side, int id)
{
    // Keep the Stop connection free while a task-state query is waiting for RC.
    return invoke(arms_[side].motion_rpc, [id](Robot & robot) {
        return robot.get_noneblock_taskstate(id);
    }, "get_noneblock_taskstate");
}

int DucoDriver::waitForTasks(const std::shared_ptr<Job> & job, const std::array<int, 2> & ids)
{
    const auto start = Clock::now();
    while (rclcpp::ok() && !job->stopped && !shutting_down_ &&
        std::chrono::duration<double>(Clock::now() - start).count() < task_timeout_)
    {
        bool finished = true;
        for (std::size_t i = 0; i < ids.size(); ++i) {
            if (!(job->mask & (1u << i))) {continue;}
            const int state = taskState(i, ids[i]);
            if (state == DucoAPI::ST_Finished) {continue;}
            if (state != DucoAPI::ST_Idle && state != DucoAPI::ST_Running &&
                state != DucoAPI::ST_Paused)
            {
                return state;
            }
            finished = false;
        }
        if (finished) {return DucoAPI::ST_Finished;}
        std::this_thread::sleep_for(20ms);
    }
    return job->stopped ? DucoAPI::ST_Stopped : rpc_error;
}

void DucoDriver::runBackground(std::function<void()> work)
{
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    jobs_.push_back(std::async(std::launch::async, std::move(work)));
}
}  // namespace duco_humanoid_driver

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        auto driver = std::make_shared<duco_humanoid_driver::DucoDriver>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 6);
        executor.add_node(driver);
        executor.spin();
        executor.remove_node(driver);
    } catch (const std::exception & e) {
        RCLCPP_ERROR(rclcpp::get_logger("DucoDriver"), "%s", e.what());
        result = 1;
    }
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return result;
}
