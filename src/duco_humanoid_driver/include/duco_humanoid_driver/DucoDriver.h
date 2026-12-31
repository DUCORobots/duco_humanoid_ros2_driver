#pragma once

#include "duco_humanoid_driver/DucoCobot.h"

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <duco_msg/msg/humanoid_robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <string>

namespace duco_humanoid_driver
{
class DucoDriver : public rclcpp::Node
{
public:
    DucoDriver();
    ~DucoDriver() override;

private:
    using Action = control_msgs::action::FollowJointTrajectory;
    using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
    using Robot = DucoAPI::DucoCobot;
    using Command = std::function<int(Robot &)>;
    using Clock = std::chrono::steady_clock;
    static constexpr std::size_t joint_count = 7;
    static constexpr unsigned both_arms = 3;
    static constexpr int rpc_error = -1;
    static constexpr int stop_id_unavailable = -2;

    enum class Motion {trajectory, move, servo, servo_service};
    enum class ServoMode {joint, pose, linear, tcp};
    struct StopAttempt
    {
        explicit StopAttempt(bool blocking) : block(blocking) {}
        const bool block;
        Clock::time_point warn_at;
        std::shared_future<int> submission;
        std::shared_future<int> result;
        bool warned{false};  // Protected by motion_mutex_.
        bool reported{false};  // Protected by motion_mutex_.
    };
    using Stops = std::array<std::shared_ptr<StopAttempt>, 2>;
    struct StopReply
    {
        Stops stops;
        std::optional<std::size_t> submission_side;
        bool reused;
        std::function<void(int)> send;
    };
    struct Job
    {
        Job(unsigned sides, Motion kind) : mask(sides), type(kind) {}
        unsigned mask;
        Motion type;
        std::atomic<bool> stopped{false};
        // The remaining fields are protected by motion_mutex_.
        bool cancel_requested{false};
        bool execution_done{false};
        std::array<int, 2> task_ids{rpc_error, rpc_error};
        unsigned staged_arms{0};
        Stops stops;
        std::optional<std::size_t> disabled_arm;
        std::shared_ptr<GoalHandle> goal;
        std::shared_ptr<Action::Result> result;
        bool succeeded{false};
    };

    struct Connection
    {
        std::unique_ptr<Robot> robot;
        std::mutex mutex;
        bool connected{false};

        void configure(const std::string & ip, unsigned port);
        void call(const std::function<void(Robot &)> & operation);
    };

    struct Arm
    {
        std::vector<std::string> joints;
        Connection status_rpc;
        Connection motion_rpc;
        Connection control_rpc;
        std::shared_ptr<Connection> stop_rpc;
        std::shared_ptr<Job> owner;
        bool stop_unconfirmed{false};
        std::shared_ptr<StopAttempt> stop_attempt;
        int unconfirmed_task_id{rpc_error};
        bool clear_track_after_stop{false};
        std::atomic<bool> motion_enabled{false};
        Clock::time_point last_joint_state_warning{};  // Only accessed by this arm's joint state timer.
        bool last_reported_enabled{false};  // Only accessed by this arm's state timer.
        Clock::time_point last_status_dump{};  // Only accessed by this arm's state timer.
        std::optional<ServoMode> servo_mode;
        Command pending_servo;
        Clock::time_point last_servo;
    };

    static unsigned armMask(int index);
    static std::string armLabel(int index);
    static bool validVector(const std::vector<double> & values, std::size_t length);
    std::vector<double> readPositions(std::size_t side);
    void publishJointState(std::size_t side);
    void pollRobotState(std::size_t side);
    void handleExternalDisable(std::size_t side, int state);
    bool motionEnabled(unsigned mask) const;
    void setupTrajectoryActions();
    void setupControlInterfaces();

    // The mutex orders motion ownership, command submission and stop requests.
    bool stopInterlockLocked() const;
    std::shared_ptr<Job> reserveMotion(unsigned mask, Motion type);
    void releaseMotion(const std::shared_ptr<Job> & job);
    void requestStopLocked(const std::shared_ptr<Job> & job);
    Stops requestCoordinatedStopLocked(unsigned mask, bool block = false);
    std::shared_ptr<StopAttempt> requestArmStopLocked(std::size_t side, bool block);
    static std::optional<int> stopResult(const Stops & stops, bool wait_for_all = true);
    static int waitForStopCleanup(const Stops & stops);
    void flushStopReplies();
    void processMotion();
    int taskState(std::size_t side, int id);
    int waitForTasks(const std::shared_ptr<Job> & job, const std::array<int, 2> & ids);
    void runBackground(std::function<void()> work);

    using Tracks = std::array<std::vector<std::vector<double>>, 2>;
    bool makeTracks(const Action::Goal & goal, unsigned mask, Tracks & tracks) const;
    void executeTrajectory(std::shared_ptr<GoalHandle> handle, std::shared_ptr<Job> job);
    void submitServo(int index, ServoMode mode, Command command);
    void processServo();

    int invoke(Connection & connection, const Command & command, const char * operation);
    std::array<Arm, 2> arms_;
    std::mutex motion_mutex_;
    std::vector<StopReply> stop_replies_;  // Protected by motion_mutex_.
    std::shared_ptr<std::atomic<bool>> stop_workers_exit_{std::make_shared<std::atomic<bool>>(false)};
    std::mutex jobs_mutex_;
    std::vector<std::future<void>> jobs_;
    std::map<rclcpp_action::GoalUUID, std::shared_ptr<Job>> action_jobs_;
    std::vector<rclcpp_action::Server<Action>::SharedPtr> action_servers_;
    std::vector<rclcpp::ServiceBase::SharedPtr> services_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
    std::vector<rclcpp::CallbackGroup::SharedPtr> groups_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    std::array<rclcpp::Publisher<duco_msg::msg::HumanoidRobotState>::SharedPtr, 2> robot_state_pubs_;
    std::array<rclcpp::TimerBase::SharedPtr, 2> robot_state_timers_;
    std::array<rclcpp::TimerBase::SharedPtr, 2> joint_state_timers_;
    rclcpp::TimerBase::SharedPtr servo_timer_;
    rclcpp::TimerBase::SharedPtr jobs_timer_;
    std::atomic<bool> shutting_down_{false};
    std::string interface_prefix_;
    std::chrono::milliseconds servo_watchdog_{100};
    std::chrono::milliseconds stop_warning_after_{2000};
    bool dump_robot_status_{false};
    double track_velocity_{1.5};
    double track_acceleration_{1.0};
    double track_goal_tolerance_{0.02};
    double task_timeout_{120.0};
};
}  // namespace duco_humanoid_driver
