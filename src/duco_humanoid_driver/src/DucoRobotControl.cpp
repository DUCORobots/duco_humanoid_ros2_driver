#include "duco_humanoid_driver/DucoDriver.h"

#include <duco_msg/msg/servo_joint_command.hpp>
#include <duco_msg/msg/servo_joint_pose_command.hpp>
#include <duco_msg/msg/servo_linear_command.hpp>
#include <duco_msg/msg/servo_tcp_command.hpp>
#include <duco_msg/srv/robot_control.hpp>
#include <duco_msg/srv/robot_io_control.hpp>
#include <duco_msg/srv/robot_move.hpp>
#include <duco_msg/srv/robot_task_state_rquest.hpp>

#include <cmath>

namespace duco_humanoid_driver
{
void DucoDriver::submitServo(int index, ServoMode mode, Command command)
{
    const unsigned mask = armMask(index);
    if (!mask) {return;}
    std::lock_guard<std::mutex> lock(motion_mutex_);
    auto & arm = arms_[index];
    if (!arm.owner) {
        reserveMotion(mask, Motion::servo);
    }
    if (stopInterlockLocked() || !arm.motion_enabled || !arm.owner ||
        arm.owner->type != Motion::servo || arm.owner->stopped ||
        (arm.servo_mode && *arm.servo_mode != mode))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "Rejected Servo command for %s: not enabled, busy, different mode, or stop unconfirmed",
            armLabel(index).c_str());
        return;
    }
    arm.servo_mode = mode;
    arm.pending_servo = std::move(command);
    arm.last_servo = Clock::now();
}

void DucoDriver::processServo()
{
    std::lock_guard<std::mutex> lock(motion_mutex_);
    if (stopInterlockLocked()) {return;}
    for (std::size_t i = 0; i < arms_.size(); ++i) {
        auto & arm = arms_[i];
        auto job = arm.owner;
        if (!job || job->type != Motion::servo || job->stopped) {continue;}
        if (Clock::now() - arm.last_servo >= servo_watchdog_) {
            RCLCPP_WARN(get_logger(), "Servo watchdog expired for %s", armLabel(i).c_str());
            requestStopLocked(job);
        } else if (!arm.motion_enabled) {
            arm.pending_servo = {};
        } else if (arm.pending_servo) {
            auto command = std::move(arm.pending_servo);
            arm.pending_servo = {};
            if (invoke(arm.motion_rpc, command, "Servo") < 0) {
                requestStopLocked(job);
            }
        }
    }
}

void DucoDriver::setupControlInterfaces()
{
    using namespace duco_msg;
    const auto group = [this] {
        auto value = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        groups_.push_back(value);
        return value;
    };
    const auto move_group = group();
    const auto control_group = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    groups_.push_back(control_group);
    const auto auxiliary_group = group();
    rclcpp::SubscriptionOptions options;
    options.callback_group = group();
    const auto qos = rclcpp::QoS(1).best_effort();

    const auto service = [this](auto tag, const char * name, auto callback, auto callback_group) {
        using S = decltype(tag);
        services_.push_back(create_service<S>(interface_prefix_ + name,
            [callback](const typename S::Request::SharedPtr req, typename S::Response::SharedPtr res) {
                res->response = std::to_string(callback(*req));
            }, rmw_qos_profile_services_default, callback_group));
    };

    service(srv::RobotMove{}, "/robot_move", [this](const auto & req) -> int {
        const unsigned mask = armMask(req.arm_num);
        if (!mask || !std::isfinite(req.v) || req.v <= 0 ||
            !std::isfinite(req.a) || req.a <= 0 || !std::isfinite(req.r) || req.r < 0)
        {
            return rpc_error;
        }
        const std::vector<double> q(req.q.begin(), req.q.end());
        const std::vector<double> p(req.p.begin(), req.p.end());
        const auto & name = req.command;
        const bool joint = name == "movej" || name == "movej2" || name == "servoj";
        const bool tcp = name == "movetcp" || name == "servotcp";
        const bool pose = name == "movejpose" || name == "movejpose2" || name == "movel" ||
            name == "servojpose" || name == "servol";
        if ((!joint && !tcp && !pose) ||
            (joint && !validVector(q, joint_count)) ||
            ((tcp || pose) && !validVector(p, 6)) ||
            (pose && !q.empty() && !validVector(q, joint_count)))
        {
            RCLCPP_WARN(get_logger(), "Invalid RobotMove request for %s", armLabel(req.arm_num).c_str());
            return rpc_error;
        }
        const bool servo = name.rfind("servo", 0) == 0;
        std::shared_ptr<Job> job;
        int id;
        {
            std::lock_guard<std::mutex> lock(motion_mutex_);
            job = reserveMotion(mask, servo ? Motion::servo_service : Motion::move);
            if (!job) {return rpc_error;}
            id = invoke(arms_[req.arm_num].motion_rpc, [&](Robot & robot) {
                const auto v = req.v, a = req.a, r = req.r;
                if (name == "movej") {
                    return robot.movej(q, v, a, r, false);
                }
                if (name == "movej2") {
                    return robot.movej2(q, v, a, r, false);
                }
                if (name == "movejpose") {
                    return robot.movej_pose(p, v, a, r, q, req.tool, req.wobj, false);
                }
                if (name == "movejpose2") {
                    return robot.movej_pose2(p, v, a, r, q, req.tool, req.wobj, false);
                }
                if (name == "movel") {
                    return robot.movel(p, v, a, r, q, req.tool, req.wobj, false);
                }
                if (name == "movetcp") {
                    return robot.tcp_move(p, v, a, r, req.tool, false);
                }
                if (name == "servoj") {
                    return robot.servoj(q, v, a, false);
                }
                if (name == "servojpose") {
                    return robot.servoj_pose(p, v, a, q, req.tool, req.wobj, false);
                }
                if (name == "servol") {
                    return robot.servol(p, v, a, q, req.tool, req.wobj, false);
                }
                return robot.servo_tcp(p, v, a, req.tool, false);
            }, "RobotMove RPC");
            job->task_ids[req.arm_num] = id;
            if (id < 0) {
                requestStopLocked(job);
                job->execution_done = true;
                return id;
            }
        }

        std::array<int, 2> ids{rpc_error, rpc_error};
        ids[req.arm_num] = id;
        const auto finish = [this, job, ids] {
            int state = waitForTasks(job, ids);
            Stops stops;
            {
                std::lock_guard<std::mutex> lock(motion_mutex_);
                if (job->stopped) {state = DucoAPI::ST_Stopped;}
                if (state != DucoAPI::ST_Finished) {requestStopLocked(job);}
                stops = job->stops;
                job->execution_done = true;
            }
            if (waitForStopCleanup(stops) != DucoAPI::ST_Finished) {return rpc_error;}
            return state;
        };
        if (req.block) {return finish();}
        runBackground([finish] {finish();});
        return id;
    }, move_group);

    const auto control_command = [this](const srv::RobotControl::Request & req) -> int {
        const unsigned mask = armMask(req.arm_num);
        if (!mask) {return rpc_error;}
        std::lock_guard<std::mutex> lock(motion_mutex_);
        auto & arm = arms_[req.arm_num];
        if (req.command == "pause" || req.command == "resume") {
            if (req.command == "resume" && (!arm.motion_enabled || stopInterlockLocked())) {
                return rpc_error;
            }
            if (arm.owner && (arm.owner->type == Motion::servo ||
                arm.owner->type == Motion::servo_service ||
                arm.owner->mask == both_arms || arm.owner->stopped))
            {
                return rpc_error;
            }
            return invoke(arm.control_rpc, [&](Robot & robot) {
                return req.command == "pause" ? robot.pause(req.block) : robot.resume(req.block);
            }, "pause/resume");
        }
        if (arm.owner && req.command != "disable" && req.command != "poweroff") {return rpc_error;}
        if (arm.owner) {
            auto job = arm.owner;
            requestStopLocked(job);
        }
        return invoke(arm.control_rpc, [&](Robot & robot) -> int {
            if (req.command == "poweron") {
                return robot.power_on(req.block);
            }
            if (req.command == "enable") {
                return robot.enable(req.block);
            }
            if (req.command == "disable") {
                return robot.disable(req.block);
            }
            if (req.command == "poweroff") {
                return robot.power_off(req.block);
            }
            return rpc_error;
        }, "RobotControl RPC");
    };

    using Control = srv::RobotControl;
    services_.push_back(create_service<Control>(interface_prefix_ + "/robot_control",
        [this, control_command](const std::shared_ptr<rclcpp::Service<Control>> handle,
            const std::shared_ptr<rmw_request_id_t> header,
            const std::shared_ptr<Control::Request> req) {
            const auto send = [logger = get_logger(), handle, header](int value) {
                Control::Response response;
                response.response = std::to_string(value);
                try {
                    handle->send_response(*header, response);
                } catch (const std::exception & e) {
                    RCLCPP_WARN(logger, "Could not send RobotControl response: %s", e.what());
                }
            };
            if (req->command != "stop") {
                send(control_command(*req));
                return;
            }
            const unsigned mask = armMask(req->arm_num);
            if (!mask) {send(rpc_error); return;}

            bool id_unavailable = false;
            {
                std::lock_guard<std::mutex> lock(motion_mutex_);
                const auto side = static_cast<std::size_t>(req->arm_num);
                const auto & attempt = arms_[side].stop_attempt;
                const bool reused = attempt && !attempt->reported;
                id_unavailable = reused && attempt->block && !req->block;
                if (!id_unavailable) {
                    auto stops = requestCoordinatedStopLocked(mask, req->block);
                    // Defer the reply without occupying an executor thread.
                    constexpr std::size_t max_stop_replies = 16;
                    if (stop_replies_.size() < max_stop_replies) {
                        std::optional<std::size_t> submission_side;
                        if (!req->block) {submission_side = side;}
                        stop_replies_.push_back({std::move(stops), submission_side, reused, send});
                        return;
                    }
                }
            }
            if (id_unavailable) {
                RCLCPP_INFO(get_logger(),
                    "%s: blocking Stop already in progress; no RC task ID, not resending",
                    armLabel(req->arm_num).c_str());
                send(stop_id_unavailable);
                return;
            }
            RCLCPP_WARN(get_logger(), "Stop requested, but too many Stop responses are pending");
            send(rpc_error);
        }, rmw_qos_profile_services_default, control_group));

    service(srv::RobotTaskStateRquest{}, "/robot_task_state_request", [this](const auto & req) -> int {
        if (!armMask(req.arm_num)) {return rpc_error;}
        try {
            std::size_t end;
            const int id = std::stoi(req.id, &end);
            return end == req.id.size() && id >= 0 ? taskState(req.arm_num, id) : rpc_error;
        } catch (const std::exception &) {
            return rpc_error;
        }
    }, auxiliary_group);

    service(srv::RobotIoControl{}, "/robot_io_control", [this](const auto & req) -> int {
        if (!armMask(req.arm_num) || req.type != 1 || req.port < 1 || req.port > 2) {
            RCLCPP_WARN(get_logger(), "Human-arm SDK supports tool digital IO on ports 1 and 2");
            return rpc_error;
        }
        return invoke(arms_[req.arm_num].control_rpc, [&](Robot & robot) -> int {
            if (req.command == "setIo" || req.command == "SetIo") {
                return robot.set_tool_digital_out(req.port, req.value, req.block);
            }
            if (req.command == "getIo" || req.command == "GetIo") {
                return robot.get_tool_digital_in(req.port);
            }
            return rpc_error;
        }, "RobotIoControl RPC");
    }, auxiliary_group);

    const auto subscribe = [this, &qos, &options](auto tag, const char * topic, auto callback) {
        using M = decltype(tag);
        subscriptions_.push_back(create_subscription<M>(interface_prefix_ + topic, qos,
            [this, callback](const typename M::SharedPtr msg) {
                if (!armMask(msg->arm_num) || !std::isfinite(msg->v) || msg->v <= 0 ||
                    !std::isfinite(msg->a) || msg->a <= 0 || !callback(*msg))
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        "Invalid Servo target for %s", armLabel(msg->arm_num).c_str());
                }
            }, options));
    };
    subscribe(msg::ServoJointCommand{}, "/servo_joint_command", [this](const auto & msg) {
        if (!validVector(msg.q, joint_count)) {return false;}
        submitServo(msg.arm_num, ServoMode::joint, [msg](Robot & robot) {
            return robot.servoj(msg.q, msg.v, msg.a, false);
        });
        return true;
    });
    const auto pose = [this](const auto & msg, ServoMode mode) {
        if (!validVector(msg.p, 6) || (!msg.q_near.empty() && !validVector(msg.q_near, joint_count))) {
            return false;
        }
        submitServo(msg.arm_num, mode, [msg, mode](Robot & robot) {
            if (mode == ServoMode::pose) {
                return robot.servoj_pose(msg.p, msg.v, msg.a, msg.q_near, msg.tool, msg.wobj, false);
            }
            return robot.servol(msg.p, msg.v, msg.a, msg.q_near, msg.tool, msg.wobj, false);
        });
        return true;
    };
    subscribe(msg::ServoJointPoseCommand{}, "/servo_joint_pose_command",
        [pose](const auto & msg) {
            return pose(msg, ServoMode::pose);
        });
    subscribe(msg::ServoLinearCommand{}, "/servo_linear_command",
        [pose](const auto & msg) {
            return pose(msg, ServoMode::linear);
        });
    subscribe(msg::ServoTcpCommand{}, "/servo_tcp_command", [this](const auto & msg) {
        if (!validVector(msg.p, 6)) {
            return false;
        }
        submitServo(msg.arm_num, ServoMode::tcp, [msg](Robot & robot) {
            return robot.servo_tcp(msg.p, msg.v, msg.a, msg.tool, false);
        });
        return true;
    });
}
}  // namespace duco_humanoid_driver
