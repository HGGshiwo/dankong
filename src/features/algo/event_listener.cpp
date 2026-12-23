#include "features/algo/event_listener.hpp"

#include <cstdlib>

#include "states/follow_state.hpp"
#include "states/hover_state.hpp"
#include "states/state_utils.hpp"
#include "states/waypoint_state.hpp"

// 构造函数实现
AlgoEventListener::AlgoEventListener() : nh_() {
    recorder_ = std::make_shared<BagRecorder>(nh_);

    set_gimbal_client_ =
        std::make_shared<ServiceClient<rsos_msgs::SetGimbalAngle>>(
            "/UAV0/sensor/serial_gimbal/set_gimbal_angle",
            [](rsos_msgs::SetGimbalAngle srv) { return srv.response.success; });

    set_exposure_client_ =
        std::make_shared<ServiceClient<rsos_msgs::SetCameraExposure>>(
            "/UAV0/sensor/video11_camera/set_exposure",
            [](rsos_msgs::SetCameraExposure srv) {
                return srv.response.success;
            });

    target_lla_pub_ = nh_.advertise<geometry_msgs::PointStamped>(
        "/UAV0/perception/object_location/obj_lla", 10);
}

// on_event 各重载实现
void AlgoEventListener::on_event(const EnableDetectEvent& event,
                                 RobotContext& ctx) {
    auto detect_map_ = GlobalConfig.GetConfig().detect_map.get();
    auto target_it = detect_map_.find(event.type);
    if (target_it == detect_map_.end()) {
        event.reject("can not find event: " + event.type);
        return;
    }
    for (auto it = detect_map_.begin(); it != detect_map_.end(); ++it) {
        if (it == target_it)
            nh_.setParam(it->second, true);
        else
            nh_.setParam(it->second, false);
    }
    nh_.setParam(
        "/UAV0/perception/object_location/object_location_node/enable_send",
        true);
    ctx.detect_type.store(event.type);

    // 检测期间限制航点巡航速度 (RAII 句柄, 关闭检测时自动注销)
    ctx.speed_limit_token = std::make_shared<SpeedLimitToken>();
    ctx.speed_limit_token->id = ctx.tracker->add_speed_limit_cb("detect", [] {
        return GlobalConfig.GetConfig().detect_cruise_speed.get();
    });
    ctx.speed_limit_token->owner = ctx.tracker.get();
    spdlog::info(
        "[Algo] detect enabled, waypoint cruise speed limited to "
        "{:.2f} m/s",
        GlobalConfig.GetConfig().detect_cruise_speed.get());
    event.resolve({"success", "OK"});
}

void AlgoEventListener::on_event(const DisableDetectEvent& event,
                                 RobotContext& ctx) {
    auto detect_map_ = GlobalConfig.GetConfig().detect_map.get();

    for (auto& [k, v] : detect_map_) {
        nh_.setParam(v, false);
    }
    nh_.setParam(
        "/UAV0/perception/object_location/object_location_node/enable_send",
        false);
    // 用空串表示未开启检测, 与前端 state_bool 的真假判断一致
    ctx.detect_type.store("");
    if (ctx.speed_limit_token) {
        ctx.speed_limit_token.reset();
        spdlog::info("[Algo] detect disabled, waypoint cruise speed restored");
    }

    // 关闭检测时若正在跟随, 同步退出跟随 (与 /stop_follow 行为一致)
    if (ctx.engine->is_active_state<FollowState>()) {
        ctx.stop_follow_stamp.store(ctx.engine->get_time_provider()->now());
        if (ctx.engine->is_active_state<HoverState>()) {
            ctx.engine->step<HoverState>();
        } else if (ctx.engine->is_active_state<WaypointState>()) {
            ctx.engine->step<WaypointState::LiftingState>();
        } else {
            spdlog::warn("unknow state: {}, switch to hover",
                         ctx.engine->get_state_name());
            ctx.engine->step<HoverState>();
        }
        spdlog::info(
            "[Algo] detect disabled while following, exited FollowState");
    }
    event.resolve({"success", "OK"});
}

void AlgoEventListener::on_event(const GetDetectEvent& event,
                                 RobotContext& ctx) {
    auto detect_type = ctx.detect_type.load();
    event.resolve({"success", detect_type});
}

void AlgoEventListener::on_event(const StartRecordEvent& event,
                                 RobotContext& ctx) {
    auto& cfg = GlobalConfig.GetConfig();
    auto err = recorder_->start(
        event.bag_name, cfg.record_path.get(), cfg.record_topics.get(),
        cfg.record_compression.get(), cfg.record_split_mb.get());
    if (err.empty()) {
        ctx.recording.store(true);
        event.resolve({"success", recorder_->bag_path()});
    } else {
        event.reject(err);
    }
}

void AlgoEventListener::on_event(const StopRecordEvent& event,
                                 RobotContext& ctx) {
    // 幂等: 未在录制时直接成功, 避免 Landing->Ground 等多处兜底重复派发报错
    if (!ctx.recording.load()) {
        event.resolve({"success", "OK"});
        return;
    }
    auto err = recorder_->stop();
    if (err.empty()) {
        ctx.recording.store(false);
        event.resolve({"success", "OK"});
    } else {
        event.reject(err);
    }
}

void AlgoEventListener::on_event(const GetGimbalEvent& event,
                                 RobotContext& ctx) {
    std::string mode;
    double angle;
    nh_.param<std::string>("/UAV0/sensor/serial_gimbal/angle_mode", mode, "");
    nh_.param<double>("/UAV0/sensor/serial_gimbal/gimbal_angle", angle, 0.0);
    auto j = nlohmann::json{"success", {{"mode", mode}, {"angle", angle}}};
    event.resolve({"success", j});
}

void AlgoEventListener::on_event(const SetGimbalEvent& event,
                                 RobotContext& ctx) {
    rsos_msgs::SetGimbalAngle srv;
    srv.request.mode = event.mode;
    srv.request.angle = event.angle;
    if (set_gimbal_client_->call(srv)) {
        event.resolve({"success", srv.response.message});
    } else {
        event.reject(srv.response.message);
    }
}

void AlgoEventListener::on_event(const GetExposureEvent& event,
                                 RobotContext& ctx) {
    double shutter, shutter_max, shutter_min, shutter_step;
    double sens, sens_max, sens_min, sens_step;
    nh_.param<double>("/UAV0/sensor/video11_camera/shutter", shutter, 50.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/shutter_max", shutter_max,
                      100.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/shutter_min", shutter_min,
                      0.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/shutter_step", shutter_step,
                      1.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/ISO", sens, 50.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/ISO_max", sens_max, 100.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/ISO_min", sens_min, 0.0);
    nh_.param<double>("/UAV0/sensor/video11_camera/ISO_step", sens_step, 2.0);

    nlohmann::json json_data{{"shutter",
                              {{"value", shutter},
                               {"max", shutter_max},
                               {"min", shutter_min},
                               {"step", shutter_step}}},
                             {"sensitivity",
                              {{"value", sens},
                               {"max", sens_max},
                               {"min", sens_min},
                               {"step", sens_step}}}};
    event.resolve({"success", json_data});
}

void AlgoEventListener::on_event(const SetExposureEvent& event,
                                 RobotContext& ctx) {
    rsos_msgs::SetCameraExposure srv;
    srv.request.shutter = event.shutter;
    srv.request.sensitivity = event.sensitivity;

    if (set_exposure_client_->call(srv))
        event.resolve({"success", srv.response.message});
    else
        event.reject(srv.response.message);
}

void AlgoEventListener::on_event(const DetectEvent& event, RobotContext& ctx) {
    // score < 0 表示无有效目标 (如 object_location 未使能/丢目标时发的空包),
    // 不允许触发新进入跟随模式 (已处于 FollowState 时由状态自身处理)
    if (event.score < 0) {
        return;
    }
    // 冷却时间可用环境变量 DK_FOLLOW_COOL_TIME 覆盖 (SITL 测试用), 默认100s
    static const double FOLLOW_COOL_TIME = [] {
        if (const char* s = std::getenv("DK_FOLLOW_COOL_TIME")) {
            auto v = std::atof(s);
            if (v >= 0) {
                spdlog::warn("[Algo] DK_FOLLOW_COOL_TIME override: {}s", v);
                return v;
            }
        }
        return 100.0;
    }();
    if (ctx.engine->get_time_provider()->now() - ctx.stop_follow_stamp.load() <
        FOLLOW_COOL_TIME) {
        return;
    }

    if (ctx.engine->template is_active_state<FollowState>()) {
        return;  // 已经在跟随，则不进行捕获，注意跟随中可能仍然在Hover
    }
    if (ctx.engine->template is_active_state<HoverState>()) {
        if (!state_utils::ensure_guided(ctx)) {
            return;
        }
        ctx.engine->template step<FollowState<HoverState>>(
            std::forward_as_tuple(event, ctx));
    } else if (ctx.engine->template is_active_state<WaypointState>()) {
        if (!state_utils::ensure_guided(ctx)) {
            return;
        }
        ctx.engine->template step<FollowState<WaypointState>>(
            std::forward_as_tuple(event, ctx));
    }
    // 不支持的类型
    return;
}

void AlgoEventListener::on_event(const DetectTargetEvent& event,
                                 RobotContext& ctx) {
    // 与 mavproxy_ros target_cb 对齐: ENU 目标已由 FollowState 转成
    // {lon, lat, alt}, 这里原样发布给下游 (obj_lla)
    geometry_msgs::PointStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = ros::Time::now();
    goal.point.x = event.pos.x();
    goal.point.y = event.pos.y();
    goal.point.z = event.pos.z();
    target_lla_pub_.publish(goal);
}

void AlgoEventListener::on_event(const StopFollowEvent& event,
                                 RobotContext& ctx) {
    auto cur_name = ctx.engine->get_state_name();
    if (cur_name != "跟随模式") {
        event.reject("非跟随模式调用无效! 当前状态：" + cur_name);
        return;
    }
    event.resolve({"success", "OK"});
    ctx.stop_follow_stamp.store(ctx.engine->get_time_provider()->now());
    if (ctx.engine->is_active_state<HoverState>()) {
        ctx.engine->step<HoverState>();
    } else if (ctx.engine->is_active_state<WaypointState>()) {
        ctx.engine->step<WaypointState::LiftingState>();
    } else {
        spdlog::warn("unknow state: {}, switch to hover", cur_name);
        ctx.engine->step<HoverState>();
    }
}

void AlgoEventListener::on_event(const EnablePlannerEvent& event,
                                 RobotContext& ctx) {
    ctx.planner_enable.store(true);
    event.resolve({"success", "OK"});
}

void AlgoEventListener::on_event(const DisablePlannerEvent& event,
                                 RobotContext& ctx) {
    ctx.planner_enable.store(false);
    event.resolve({"success", "OK"});
}
