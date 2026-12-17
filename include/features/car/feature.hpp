#ifdef USE_ROS
#include <sensor_msgs/Range.h>
#endif
#include <spdlog/spdlog.h>

#include <string>

#include "./context.hpp"
#include "core/engine.hpp"
#include "core/event_result.hpp"
#include "core/tag.hpp"
#include "dk/RosTimeProvider.hpp"
#include "dk/adapters/can/can_adapter.hpp"
#include "dk/adapters/web/adapter.hpp"
#include "event_listener.hpp"
#include "events.hpp"
#include "ipc_vcu_zrd.h"
#include "robot/car.hpp"
#include "robot_context.hpp"
#include "utils/fixed_string64.hpp"
#include "utils/throttle.hpp"

FixedString64 gear_to_str(int gear) {
    switch (gear) {
        case 0:
            return "P";
        case 1:
            return "R";
        case 2:
            return "N";
        case 3:
            return "D";
    }
    return std::string("UNKNOWN") + std::to_string(gear);
}

FixedString64 drive_mode_to_str(int drive_mode) {
    switch (drive_mode) {
        case 0:
            return "手动控制";
        case 1:
            return "程序控制";
        case 2:
            return "遥控器控制";
    }
    return std::string("UNKNOWN") + std::to_string(drive_mode);
}

FixedString64 car_state_to_str(int car_state) {
    switch (car_state) {
        case 0:
            return "未知";
        case 1:
            return "就绪";
        case 2:
            return "关机";
    }
    return std::string("UNKNOWN") + std::to_string(car_state);
}

// 0x201 反馈限频日志状态: 挡位/驾驶模式/急停变化立即打, 无变化周期心跳
// (此前反馈帧完全不进日志, 排查只能靠 0x210 指令帧反推)
struct CarFeedbackLog {
    Throttle heartbeat{200};  // 周期心跳间隔 (CAN 帧数)
    int last_gear = -1;
    int last_drive_mode = -1;
    int last_epo_sts = -1;
};

struct CarFeature {
    static void setup(TagInit, RobotContext& ctx) {
        ctx.can_client =
            std::make_shared<CanClient>(GlobalConfig.GetConfig().can_name);
        ctx.robot = std::make_shared<Car>(
            std::make_shared<MavsdkDrone>(
                ctx.engine->get_context().mavsdk_system),
            ctx.can_client, ctx.engine->get_time_provider());
    }

    static void setup(
        TagWeb, std::shared_ptr<dk::WebAdapter<RobotContext, Engine>>& web) {
        web->template register_route<LightEvent, EventResult>(
            boost::beast::http::verb::post, "/light/set");
        web->template register_route<HornEvent, EventResult>(
            boost::beast::http::verb::post, "/horn/set");
    }

    static void setup(
        TagCan, std::shared_ptr<dk::CanAdapter<RobotContext, Engine>>& can) {
        can->bind_context(
            0x201,
            [log = std::make_shared<CarFeedbackLog>()](
                const std::vector<uint8_t>& data, auto& ctx) -> void {
                struct ipc_vcu_zrd_ipc_201_t unpacked_data;
                if (data.size() != 8) {
                    spdlog::error("Error 201 data size: {}", data.size());
                    return;
                }
                ipc_vcu_zrd_ipc_201_unpack(&unpacked_data, data.data(),
                                           data.size());

                // 挡位去抖计时: 进入 P/N 记起点, 回到 R/D 清除。
                // 顺序保证切换边沿安全 (check_hover 是无锁快照):
                //   进 P/N: 先设 since 再写 gear -> 中间态读者看到旧挡位
                //           (R/D) 走 R/D 分支, 不会误判;
                //   回 R/D: 先写 gear 再清 since -> 中间态读者已看到 R/D,
                //           同样安全
                bool is_pn = unpacked_data.gear == 0 ||
                             unpacked_data.gear == 2;  // P 或 N
                if (is_pn) {
                    if (!ctx.gear_pn_since.load().has_value()) {
                        ctx.gear_pn_since.store(
                            ctx.engine->get_time_provider()->now());
                    }
                    ctx.gear.store(unpacked_data.gear);
                } else {
                    ctx.gear.store(unpacked_data.gear);
                    ctx.gear_pn_since.store(std::nullopt);
                }
                ctx.gear_str.store(gear_to_str(unpacked_data.gear));
                ctx.speed.store(unpacked_data.car_speed * 0.1);
                ctx.angle.store(unpacked_data.angle);
                ctx.drive_mode_raw.store(unpacked_data.drive_mode);
                ctx.drive_mode.store(
                    drive_mode_to_str(unpacked_data.drive_mode));
                ctx.estop_status.store(unpacked_data.epo_sts != 0);
                if (ctx.robot) {
                    auto car = std::static_pointer_cast<Car>(ctx.robot);
                    car->sync_feedback(unpacked_data.drive_mode,
                                       unpacked_data.gear);
                }

                if (log->last_gear != unpacked_data.gear ||
                    log->last_drive_mode != unpacked_data.drive_mode ||
                    log->last_epo_sts != unpacked_data.epo_sts ||
                    log->heartbeat.shouldLog()) {
                    spdlog::info(
                        "[Car][反馈] gear={}({}) drive_mode={} epo={} "
                        "speed={:.1f}km/h",
                        static_cast<int>(unpacked_data.gear),
                        gear_to_str(unpacked_data.gear).c_str(),
                        drive_mode_to_str(unpacked_data.drive_mode).c_str(),
                        static_cast<int>(unpacked_data.epo_sts),
                        unpacked_data.car_speed * 0.1);
                }
                log->last_gear = unpacked_data.gear;
                log->last_drive_mode = unpacked_data.drive_mode;
                log->last_epo_sts = unpacked_data.epo_sts;
            });

        can->bind_context(
            0x203, [](const std::vector<uint8_t>& data, auto& ctx) -> void {
                struct ipc_vcu_zrd_ipc_203_t unpacked_data;
                if (data.size() != 8) {
                    spdlog::error("Error 203 data size: {}", data.size());
                    return;
                }
                ipc_vcu_zrd_ipc_203_unpack(&unpacked_data, data.data(),
                                           data.size());

                ctx.battery_level.store((double)(unpacked_data.soc));
            });

        can->bind_context(
            0x260, [](const std::vector<uint8_t>& data, auto& ctx) -> void {
                struct ipc_vcu_zrd_ipc_260_t unpacked_data;
                if (data.size() != 8) {
                    spdlog::error("Error 260 data size: {}", data.size());
                    return;
                }
                ipc_vcu_zrd_ipc_260_unpack(&unpacked_data, data.data(),
                                           data.size());

                ctx.car_state.store(
                    car_state_to_str(unpacked_data.car_start_state));
            });
    }

    static void setup(TagListeners, const std::shared_ptr<Engine>& engine) {
        engine->add_listener(
            std::make_shared<CarListener>(engine->get_context()));
    }
};