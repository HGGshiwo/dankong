#pragma once
#include <Eigen/Dense>
#include <optional>
#include <stdexcept>

#include "core/event_result.hpp"
#include "core/flight_mode.hpp"
#include "dk/engine.hpp"
#include "nlohmann/json.hpp"
#include "utils/fixed_string64.hpp"

// @JSON_ENABLE
enum FinishAction {
    HOVER,
    RETURN,
    LAND,
};

// @JSON_MANUAL: 手写 to_json/from_json (见下方), 生成器跳过此 struct;
// waypoint 支持 [x,y,z] 或 [x,y] (高度缺省 DEFAULT_WAYPOINT_ALT)
struct SetWaypointEvent : dk::AsyncEvent<EventResult> {
    std::vector<Eigen::Vector3d> waypoint;
    std::optional<Eigen::Vector3d> return_enu;  // RETURN 时由受理阶段解析填充
    std::optional<std::vector<nlohmann::json>> nodeEventList;
    std::optional<double> speed;
    bool do_pland = false;
    FinishAction finish_action = FinishAction::HOVER;
    bool local = false;
    bool skip_lifting = true;
    std::vector<int> dwell_indices;
};

inline constexpr double DEFAULT_WAYPOINT_ALT = 10.0;

// ⚠️ 本 struct 序列化为手写维护: 增删字段时必须同步更新下方 to_json/from_json!
// 不依赖生成头注入的 optional/Eigen 序列化器, 全部使用基础类型 get<T>(),
// 保证任意编译单元/头文件包含顺序下均可正确实例化。
inline void to_json(nlohmann::json& j, const SetWaypointEvent& t) {
    j["waypoint"] = nlohmann::json::array();
    for (const auto& wp : t.waypoint) {
        j["waypoint"].push_back({wp.x(), wp.y(), wp.z()});
    }
    if (t.return_enu) {
        j["return_enu"] = {t.return_enu->x(), t.return_enu->y(),
                           t.return_enu->z()};
    } else {
        j["return_enu"] = nullptr;
    }
    if (t.nodeEventList) {
        j["nodeEventList"] = *t.nodeEventList;
    } else {
        j["nodeEventList"] = nullptr;
    }
    if (t.speed) {
        j["speed"] = *t.speed;
    } else {
        j["speed"] = nullptr;
    }
    j["do_pland"] = t.do_pland;
    if (t.finish_action == FinishAction::HOVER) {
        j["finish_action"] = "HOVER";
    } else if (t.finish_action == FinishAction::RETURN) {
        j["finish_action"] = "RETURN";
    } else {
        j["finish_action"] = "LAND";
    }
    j["local"] = t.local;
    j["skip_lifting"] = t.skip_lifting;
    j["dwell_indices"] = t.dwell_indices;
}

inline void from_json(const nlohmann::json& j, SetWaypointEvent& t) {
    const char* _current_key = "unknown";
    try {
        // 航点: [x,y,z] 原样; [x,y] / [x,y,null] 高度缺省补
        // DEFAULT_WAYPOINT_ALT
        _current_key = "waypoint";
        if (j.contains("waypoint") && !j.at("waypoint").is_null()) {
            t.waypoint.clear();
            for (const auto& p : j.at("waypoint")) {
                if (!p.is_array() || (p.size() != 2 && p.size() != 3)) {
                    throw std::invalid_argument(
                        "航点必须是 [x,y,z] 或 [x,y] 数组");
                }
                double z = DEFAULT_WAYPOINT_ALT;
                if (p.size() == 3 && !p.at(2).is_null()) {
                    z = p.at(2).get<double>();
                }
                t.waypoint.emplace_back(p.at(0).get<double>(),
                                        p.at(1).get<double>(), z);
            }
        }
        _current_key = "return_enu";
        if (j.contains("return_enu") && !j.at("return_enu").is_null()) {
            const auto& r = j.at("return_enu");
            t.return_enu =
                Eigen::Vector3d{r.at(0).get<double>(), r.at(1).get<double>(),
                                r.at(2).get<double>()};
        }
        _current_key = "nodeEventList";
        if (j.contains("nodeEventList") && !j.at("nodeEventList").is_null()) {
            t.nodeEventList =
                j.at("nodeEventList").get<std::vector<nlohmann::json>>();
        }
        _current_key = "speed";
        if (j.contains("speed") && !j.at("speed").is_null()) {
            t.speed = j.at("speed").get<double>();
        }
        _current_key = "do_pland";
        if (j.contains("do_pland") && !j.at("do_pland").is_null()) {
            t.do_pland = j.at("do_pland").get<bool>();
        }
        _current_key = "finish_action";
        if (j.contains("finish_action") && !j.at("finish_action").is_null()) {
            auto fa = j.at("finish_action").get<std::string>();
            if (fa == "HOVER") {
                t.finish_action = FinishAction::HOVER;
            } else if (fa == "RETURN") {
                t.finish_action = FinishAction::RETURN;
            } else if (fa == "LAND") {
                t.finish_action = FinishAction::LAND;
            } else {
                throw std::invalid_argument("Unknown finish_action: " + fa);
            }
        }
        _current_key = "local";
        if (j.contains("local") && !j.at("local").is_null()) {
            t.local = j.at("local").get<bool>();
        }
        _current_key = "skip_lifting";
        if (j.contains("skip_lifting") && !j.at("skip_lifting").is_null()) {
            t.skip_lifting = j.at("skip_lifting").get<bool>();
        }
        _current_key = "dwell_indices";
        if (j.contains("dwell_indices") && !j.at("dwell_indices").is_null()) {
            t.dwell_indices = j.at("dwell_indices").get<std::vector<int>>();
        }
    } catch (const nlohmann::json::exception& e) {
        throw std::runtime_error(
            std::string(
                "Config Load Error: Struct [SetWaypointEvent], Field [") +
            _current_key + "] - " + e.what());
    }
}

//@JSON_ENABLE
struct LandEvent : dk::AsyncEvent<EventResult> {
    bool do_pland = false;
};

//@JSON_ENABLE
struct RebootFcuEvent : dk::AsyncEvent<EventResult> {};

// @JSON_ENABLE
struct GetWpEvent : dk::AsyncEvent<EventResult> {};

// @JSON_ENABLE
struct GetGpsEvent : dk::AsyncEvent<EventResult> {};

//@JSON_ENABLE
struct GetParamEvent : dk::AsyncEvent<EventResult> {};

//@JSON_ENABLE
struct SetParamEvent : dk::AsyncEvent<EventResult> {
    nlohmann::json param;
};

// @JSON_ENABLE
struct TakeoffEvent : dk::AsyncEvent<EventResult> {
    double alt = 10.0;
};

// @JSON_ENABLE
struct SetModeEvent : dk::AsyncEvent<EventResult> {
    std::string mode;
};

// @JSON_ENABLE
struct LoiterEvent : dk::AsyncEvent<EventResult> {};

// @JSON_ENABLE
struct TestEvent : dk::AsyncEvent<EventResult> {};

// @JSON_ENABLE
struct PrearmEvent : dk::AsyncEvent<EventResult> {};

// @JSON_ENABLE
struct SetPosVelEvent : dk::AsyncEvent<EventResult> {
    // 目标位置 GPS, 支持 [lon,lat,alt] 或 [lon,lat]; 第三值 (alt) 忽略,
    // 目标高度始终为飞机当前高度
    nlohmann::json pos;
    double vel = 2;  // XY 巡航速度限制 (m/s), 不传默认 2 (同 mavproxy)
    std::optional<double>
        yaw;  // 到达后的期望偏航 (NED 系弧度); 不传=不指定朝向
    std::optional<bool> fix_yaw =
        true;  // true: 运动全程锁定目标yaw; false: 机头朝运动方向
    std::optional<double>
        timeout;  // 指令失效时间 (s); 不传用配置 posvel_timeout
};

// @JSON_ENABLE
struct DisarmEvent : dk::AsyncEvent<EventResult> {};

// @JSON_ENABLE
struct JoystickEvent : dk::AsyncEvent<EventResult> {
    double x = 0;
    double y = 0;
    double z = 0;
    double w = 0;
};

// @JSON_ENABLE
struct OldJoystickEvent : dk::AsyncEvent<EventResult> {
    double right_x = 0;
    double right_y = 0;
    double left_x = 0;
    double left_y = 0;
};

// @JSON_ENABLE
struct EnableJoystickEvent : dk::AsyncEvent<EventResult> {
    bool enable = false;
};

struct RestartEvent {};

struct FlightModeEvent {
    FlightMode prev;
    FlightMode cur;
};

struct ArmEvent {
    bool armed = false;
};

struct TakeoffDoneEvent {};

struct GlobalPositionEvent {
    double lat;
    double lon;
};

struct GlobalPositionAltEvent {
    double alt;
};

struct WpArriveEvent {};

//@JSON_ENABLE
struct ReportEvent {
    std::string data;
};  // 用于ros->ws上报