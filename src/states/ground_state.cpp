#include "states/ground_state.hpp"

#include "features/algo/events.hpp"
#include "robot_context.hpp"
#include "states/hover_state.hpp"
#include "states/state_utils.hpp"
#include "states/takeoff_state.hpp"

StateAction GroundState::on_enter(RobotContext& ctx) {
    // 落地兜底关闭录制: 看门狗可能从执行航点等非 LandState 直接切到地面,
    // 不会经过 LandState::on_exit, 漏掉 StopRecordEvent
#ifdef USE_ROS
    if (ctx.recording.load()) {
        ctx.engine->dispatch(StopRecordEvent{});
    }
#endif

    // 降落结束 (或重启回到地面): 任务返航点已消费/作废, 清理
    ctx.mission_home_enu.store(std::nullopt);

    // 进入地面态: tracker 仍在控车时立即清残留目标, 防止中止/中断后
    // 继续追踪旧航点 (2026-12-09 实车: 看门狗切地面后 tracker 仍
    // POSITION 追点, 车辆在"已停车"名义下继续倒车打满舵)。
    // mode==NONE 时不动: cmd_vel(0) 会把指令改写为 D 挡+松刹车,
    // 会覆盖 land()/loiter() 刚挂入的 P/N 挡+刹车驻车状态
    if (ctx.tracker && ctx.tracker->get_status_info().mode != "NONE") {
        ctx.tracker->send_zero_vel_cmd();
    }
    return StateAction::unhandled();
}

StateAction GroundState::on_tick(double dt, RobotContext& ctx) {
    if (ctx.robot->check_hover(ctx)) {
        LOG_STATE_STEP("HoverState");
        return step<HoverState>();
    } else {
        return StateAction::unhandled();
    }
}