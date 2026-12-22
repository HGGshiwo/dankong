#pragma once
#include <chrono>
#include <tuple>

#include "core/global_config.hpp"
#include "features/algo/events.hpp"
#include "features/tracker/tracker.hpp"
#include "state_common.hpp"
#include "states/arm_state.hpp"
#include "states/hover_state.hpp"
#include "states/state_common.hpp"
#include "states/state_utils.hpp"
#include "states/waypoint_state.hpp"

template <typename ParentState>
class FollowState : public dk::BaseState<RobotContext, FollowState<ParentState>,
                                         ParentState> {
   public:
    DetectEvent event_;

    using AllowedEvents = std::tuple<DetectEvent>;

    FollowState(const DetectEvent& event, RobotContext& ctx) : event_(event) {
        on_event(event, ctx);
    }

    static StateAction before_enter(RobotContext& ctx, const DetectEvent& event,
                                    RobotContext& /*ctx_param*/) {
        if (!ctx.arm.load()) {
            StateFlags flags{.is_follow = true};
            if (ctx.robot->should_arm_before_enter(flags)) {
                return StateAction::plan([](auto& plan, auto& /*ctx*/) {
                    plan.template push_front<ArmState>();
                });
            }
        }
        return StateAction::handled();
    }

    StateAction on_enter(RobotContext& ctx) override {
        return StateAction::unhandled();
    }

    // 退出跟随 (正常 /stop_follow 或其它状态切换) 时自动关闭检测:
    // 关闭 YOLO 开关、停止目标发送、清空 detect_type 并恢复巡航限速
    void on_exit(RobotContext& ctx) override {
        ctx.engine->dispatch(DisableDetectEvent{});
    }

    StateAction on_tick(double dt, RobotContext& ctx);

    StateAction on_event(const DetectEvent& event, RobotContext& ctx);

    static constexpr std::string_view static_name() { return "跟随模式"; }
};

template <typename ParentState>
StateAction FollowState<ParentState>::on_event(const DetectEvent& event,
                                               RobotContext& ctx) {
    Eigen::Vector3d cmd_vel =
        event.score >= 0 ? event.cmd_vel : Eigen::Vector3d::Zero();

    if (event.score >= 0) {
        auto gps = state_utils::enu_to_gps(
            ctx.lon_lat_alt.load(), ctx.pos_enu.load(), event.target_pos);
        DetectTargetEvent target_event;
        target_event.pos = gps;
        ctx.engine->dispatch_internal(target_event);
    }

    ctx.tracker->send_vel_cmd(cmd_vel, std::nullopt, std::nullopt,
                              CmdFrame::BODY);
    return StateAction::handled();
}

template <typename ParentState>
StateAction FollowState<ParentState>::on_tick(double dt, RobotContext& ctx) {
    // 必须handle住，否则走的是Hover的
    return StateAction::handled();
}