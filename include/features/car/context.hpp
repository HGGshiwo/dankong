#pragma once
#include <atomic>
#include <memory>
#include <optional>
#include <string_view>

#include "dk/adapters/can/can_client.hpp"
#include "dk/adapters/udp/udp_client.hpp"
#include "mavlink/mavsdk_drone.hpp"
#include "robot_context.hpp"
#include "utils/dirty_var.hpp"
#include "utils/fixed_string64.hpp"

struct CarContext {
    std::shared_ptr<IRobot> robot;

    std::shared_ptr<CanClient> can_client;

    DirtyVar<int> gear{0};  // 挡位 (0:P, 1:R, 2:N, 3:D)
    DirtyVar<FixedString64> gear_str{"UNKNOWN"};
    // 挡位进入 P/N 的起点时刻 (引擎时基秒), R/D 挡时为 nullopt。
    // 供 check_hover 去抖: P/N 持续超过 gear_pn_grace_sec 才判不可悬停,
    // 过滤 VCU 反馈瞬时毛刺 (2026-12-09 实车 N/D 抖动导致任务误杀+状态振荡)
    DirtyVar<std::optional<double>> gear_pn_since{std::nullopt};

    DirtyVar<double> speed{0.0};       // 车速 km/h
    DirtyVar<double> angle{0.0};       // 转向角度 °
    DirtyVar<int> drive_mode_raw{-1};  // 0:手动 1:程序 2:遥控 -1:未知
    DirtyVar<FixedString64> drive_mode{"UNKNOWN"};  // 驾驶模式
    DirtyVar<bool> estop_status{false};  // 急停状态反馈 (0:未触发)
    DirtyVar<FixedString64> car_state{"UNKNOW"};  // 车辆启动/关机

    explicit CarContext(StateRegistry& reg) {
        reg.bind("gear", gear_str, 2);
        reg.bind("speed", speed, 2);
        reg.bind("angle", angle, 2);
        reg.bind("drive_mode", drive_mode, 2);
        reg.bind("estop", estop_status, 2);
        reg.bind("car_state", car_state, 2);
    }

    static constexpr std::string_view ROBOT_TYPE = "CAR";
};