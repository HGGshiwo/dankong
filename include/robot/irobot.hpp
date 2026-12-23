#pragma once
#include <Eigen/Dense>
#include <memory>
#include <optional>

#include "core/base_tracker.hpp"
#include "dk/future.hpp"
#include "dk/state.hpp"
#include "mavlink/imavlink.hpp"
#include "plugins/telemetry/telemetry.h"

struct HoverArgs {
    std::optional<unsigned int> dog_state = std::nullopt;
    std::optional<bool> arm = std::nullopt;
    std::optional<double> throttle = std::nullopt;
    std::optional<unsigned int> gear = std::nullopt;
    // CAR 专用: 挡位已持续处于 P/N 的秒数; nullopt = 当前为 R/D 挡,
    // 或尚无任何 0x201 反馈 (启动默认 P)。供 check_hover 去抖判定
    std::optional<double> gear_pn_secs = std::nullopt;
    // CAR 专用: 0=手动控制, 1=程序控制, 2=遥控器控制; nullopt = 不校验驾驶模式
    std::optional<int> drive_mode = std::nullopt;
    std::optional<double> rangefinder_alt = std::nullopt;
    std::optional<double> rel_alt = std::nullopt;
};

struct StateFlags {
    bool is_takeoff = false;
    bool is_waypoint = false;
    bool is_follow = false;
    bool is_posvel = false;
    bool is_hover = false;
    bool is_land = false;
    bool local = false;
};

// IRobot: 纯虚接口，不依赖任何 Context 类型
// 每个具体机器人在构造时注入其专属数据，方法内部直接读取，无需 Context 参数
class IRobot : public ITrackerRuntime {
   protected:
    std::shared_ptr<IMavlink> mavlink_;

   public:
    IRobot(std::shared_ptr<IMavlink> mavlink) : mavlink_(mavlink) {}
    virtual ~IRobot() = default;

    virtual bool should_arm_before_enter(const StateFlags& flags) = 0;

    // 计算目标距离（无人机与机器狗在 Z 轴上的处理不同）
    virtual double get_distance(Eigen::Vector3d pos, Eigen::Vector3d goal) = 0;

    // 降落（无人机切换 LAND 模式，机器狗发送蹲下指令）
    virtual bool land() = 0;

    virtual bool is_prearm_enable() = 0;

    virtual bool is_alt_enable() = 0;

    // 是否需要在起飞/航点/指点/悬停/跟随等控制指令前先切入 GUIDED 模式
    // 默认 false (Dog/Car/Go2 运动控制不依赖飞控 GUIDED 模式), 仅 Drone 返回
    // true
    virtual bool needs_guided_mode() const { return false; }

    virtual bool loiter() = 0;

    virtual bool takeoff(double alt) = 0;

    virtual bool cmd_vel(Eigen::Vector4d) = 0;

    // CAR: 统一填充挡位 + P/N 持续时长 (check_hover 与 is_landed 共用,
    // 防止两处语义发散)
    template <typename T>
    void fill_car_gear_args(T& ctx, HoverArgs& args) {
        args.gear = ctx.gear.load();
        if (auto since = ctx.gear_pn_since.load()) {
            args.gear_pn_secs = ctx.engine->get_time_provider()->now() - *since;
        }
        int dm = ctx.drive_mode_raw.load();
        if (dm >= 0) {
            args.drive_mode = dm;
        }
    }

    template <typename T>
    bool check_hover(T& ctx) {
        constexpr std::string_view robot_type = T::ROBOT_TYPE;
        HoverArgs args;
        if constexpr (robot_type == "DOG") {
            args.dog_state = ctx.dog_state;
        } else if constexpr (robot_type == "DRONE") {
            args.arm = ctx.arm.load();
            args.throttle = ctx.throttle.load();
            args.rangefinder_alt = ctx.rangefinder_alt.load();
            args.rel_alt = ctx.lon_lat_alt.load().z();
        } else if constexpr (robot_type == "CAR") {
            fill_car_gear_args(ctx, args);
        } else if constexpr (robot_type == "GO2") {
        } else {
            return false;
        }
        return inner_check_hover(args);
    }

    template <typename T>
    bool is_landed(T& ctx) {
        constexpr std::string_view robot_type = T::ROBOT_TYPE;
        HoverArgs args;
        if constexpr (robot_type == "DOG") {
            args.dog_state = ctx.dog_state;
        } else if constexpr (robot_type == "DRONE") {
            args.arm = ctx.arm.load();
            args.throttle = ctx.throttle.load();
            args.rangefinder_alt = ctx.rangefinder_alt.load();
        } else if constexpr (robot_type == "CAR") {
            fill_car_gear_args(ctx, args);
        } else if constexpr (robot_type == "GO2") {
        } else {
            return false;
        }
        return inner_is_landed(args);
    }

    virtual bool inner_check_hover(HoverArgs) = 0;

    virtual bool inner_is_landed(HoverArgs) = 0;

    bool set_mode(const mavsdk::Telemetry::FlightMode& mode) {
        return mavlink_->set_mode(mode);
    }
    void set_target_type(VehicleType type) { mavlink_->set_target_type(type); }

    template <typename T>
    T get_param(std::string name, T value) {
        ApmParam data = mavlink_->get_param(name, value);
        return IMavlink::unpack<T>(data);
    }

    virtual bool set_stream_rate(int stream_id, int rate) {
        return mavlink_->set_stream_rate(stream_id, rate);
    }

    virtual bool set_msg_interval(int stream_id, int rate) {
        return mavlink_->set_msg_interval(stream_id, rate);
    }

    virtual bool arm() { return mavlink_->arm(); }

    virtual bool disarm() { return mavlink_->disarm(); }

    virtual bool reboot_fcu() { return mavlink_->reboot_fcu(); }

    virtual bool run_prearm_checks() { return mavlink_->run_prearm_checks(); }

    virtual bool pull_params() { return mavlink_->pull_params(); }

    virtual void send_rtcm_data(const uint8_t* data, size_t size) {
        mavlink_->send_rtcm_data(data, size);
    }

    virtual nlohmann::json get_all_params() {
        return mavlink_->get_all_params();
    }

    virtual bool set_param(std::string name, ApmParam value) {
        return mavlink_->set_param(name, value);
    }

    virtual bool is_prearm_msg(const std::string& text) {
        return mavlink_->is_prearm_msg(text);
    }

    virtual bool check_sensor_health(uint32_t sensor_health) {
        return mavlink_->check_sensor_health(sensor_health);
    }

    // mavros 兼容桥使用, 语义与 IMavlink 中声明一致 (pos/vel 为 NED)
    virtual bool send_position_target(uint8_t coordinate_frame,
                                      uint16_t type_mask,
                                      const Eigen::Vector3d& pos_ned,
                                      const Eigen::Vector3d& vel_ned, float yaw,
                                      float yaw_rate) {
        return mavlink_->send_position_target(coordinate_frame, type_mask,
                                              pos_ned, vel_ned, yaw, yaw_rate);
    }

    virtual IMavlink::CmdLongResult send_command_long(
        uint16_t command, uint8_t confirmation, float p1, float p2, float p3,
        float p4, float p5, float p6, float p7) {
        return mavlink_->send_command_long(command, confirmation, p1, p2, p3,
                                           p4, p5, p6, p7);
    }
};
