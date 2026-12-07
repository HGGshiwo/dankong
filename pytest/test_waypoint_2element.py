#!/usr/bin/env python
# coding=utf-8
"""2 值航点用例: 航点省略高度 ([lon, lat] / [lon, lat, null]) 时,
dankong 自动补默认高度 DEFAULT_WAYPOINT_ALT (10m)。

只校验水平到达 + 高度, 不涉及任何机头/航向断言
(航向相关验证点集中见 test_heading_todo.py, 单独测试)。

用例:
1. 地面混合下发: 首点 2 值占位 (仅作起飞高度, 缺省 10m),
   真实点 1 为 2 值 (10m), 真实点 2 显式 12m;
2. 非法输入: 单元素点 [[lon]] 应被拒绝, 状态保持地面。
"""
import time

from steps import (
    GROUND_STATES,
    EnsureGround,
    FlyWaypoint,
    Land,
    PrearmCheck,
    Sleep,
    Step,
    gps_offset,
    http_post,
    wait_gps,
)

XY_TOL = 3.0
DEFAULT_ALT = 10.0  # 与 dankong DEFAULT_WAYPOINT_ALT 一致
MOVE = 30.0  # 相对锚点的水平偏移 (m)


class FlyGround2Element(Step):
    """地面下发混合 2/3 值航点: [[0,0], [p1], [p2,12]]。

    首点为 2 值占位 (仅高度生效, 缺省 10m 即起飞高度);
    真实点 p1 为 2 值 -> 缺省 10m; p2 显式 12m。
    expected 传补全高度后的 3 值点供 FlyWaypoint 逐点校验。
    """

    name = "地面2值航点(混合)"

    def run(self, robot):
        robot.wait_state_fresh()
        lon, lat = wait_gps(robot)
        p1 = gps_offset(lon, lat, MOVE, 0.0)  # 2 值: 高度缺省
        p2 = gps_offset(lon, lat, MOVE, MOVE) + [12.0]  # 3 值: 显式高度
        raw = [
            [0, 0],  # 2 值起飞占位: 起飞高度缺省 10m
            p1,
            p2,
        ]
        print(f"2值航点(原始): {raw}")
        flyer = FlyWaypoint(
            raw,
            speed=2,
            expected=[p1 + [DEFAULT_ALT], p2],
            xy_tol=XY_TOL,
        )
        flyer.run(robot)
        flyer.check(robot)


def test_2element_ground_mixed(check):
    """地面混合下发: 起飞高度缺省 10m, p1@10m, p2@12m, 悬停后降落。"""
    check(
        [
            EnsureGround(),
            PrearmCheck(),
            FlyGround2Element(),
            Sleep(2),
            Land(),
        ]
    )


class Expect2ElementRejected(Step):
    """地面下发非法航点 ([[lon]] 单元素点), 断言被拒且状态保持地面。"""

    name = "非法航点应被拒绝"

    def run(self, robot):
        robot.wait_state_fresh()
        lon, lat = wait_gps(robot)
        res = http_post("/set_waypoint", data=dict(waypoint=[[lon]], local=False))
        if res.get("status") == "success":
            raise RuntimeError(f"非法航点未被拒绝: {res}")
        print(f"非法航点按预期被拒: {res}")
        # 解析层拒绝, 状态机不应有任何流转
        time.sleep(1)
        state = robot.get_state_name()
        if state not in GROUND_STATES:
            raise RuntimeError(f"被拒后状态异常: {state} (应保持地面)")

    def check(self, robot):
        state = robot.get_state_name()
        if state not in GROUND_STATES:
            raise RuntimeError(f"校验时状态异常: {state} (应保持地面)")
        print(f"状态保持地面: {state}")


def test_1element_rejected(check):
    """非法输入: 单元素点 [[lon]] 被拒绝, 状态保持地面。"""
    check([EnsureGround(), Expect2ElementRejected()])
