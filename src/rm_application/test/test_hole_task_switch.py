"""过洞任务保持与新任务复位测试，不连接 ROS 服务或底盘。"""

from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import py_trees
import pytest

from rm_application.behavior_tree.actions import PrepareTunnelRoute, GoToHoleEntry, PassHole
from rm_application.behavior_tree.blackboard import Blackboard
from rm_application.behavior_tree.nav_zone import NavigationResult, NavigationTask
from rm_application.behavior_tree.registry import NavigationSwitch, ReactiveSequence
from rm_application.behavior_tree_node import BehaviorTreeNode


def make_switch():
    node = SimpleNamespace(
        blackboard=Blackboard(navigation_task=NavigationTask.OCCUPY_CENTER),
        ros_interface=SimpleNamespace(
            tunnel_plan_pending=False, tunnel_plan_handle=None,
            hole_goal_pending=False, hole_goal_handle=None,
        ),
    )
    for name in (
        "prepare_new_navigation_task", "prepare_hole_pass", "finish_hole_pass",
        "is_hole_in_progress", "set_hole_entry_side",
    ):
        setattr(node, name, MethodType(getattr(BehaviorTreeNode, name), node))
    gate = SimpleNamespace(navigation_stopped=True)
    routes = {}
    children = []
    for task, entry_side in (
        (NavigationTask.OCCUPY_CENTER, "A"), (NavigationTask.RESUPPLY, "B"),
    ):
        route = SimpleNamespace(
            plan_result=NavigationResult.SUCCEEDED,
            entry_result=NavigationResult.SUCCEEDED,
            pass_result=NavigationResult.RUNNING,
            entry_side=entry_side,
            start_plan=Mock(return_value=True),
            start_entry=Mock(return_value=True),
            stop_entry=Mock(),
            start_pass=Mock(return_value=True),
        )
        plan = PrepareTunnelRoute(
            "规划", route.start_plan,
            lambda route=route: route.plan_result,
            lambda route=route: route.entry_side,
            node.set_hole_entry_side,
        )
        entry = GoToHoleEntry(
            "洞前导航", route.start_entry,
            lambda route=route: route.entry_result,
            route.stop_entry, lambda: gate.navigation_stopped,
        )
        passage = PassHole(
            "过洞", node.prepare_hole_pass, lambda: True,
            route.start_pass, lambda route=route: route.pass_result,
            node.finish_hole_pass,
        )
        final = py_trees.behaviours.Running("最终目标")
        final.update = Mock(return_value=py_trees.common.Status.RUNNING)
        route.actions = (plan, entry, passage)
        route.final = final
        routes[task] = route
        children.append(ReactiveSequence("过洞路线", [plan, entry, passage, final]))
    switch = NavigationSwitch(
        "任务切换", children,
        get_task=lambda: node.blackboard.navigation_task,
        can_start=lambda: gate.navigation_stopped,
        cases="OCCUPY_CENTER,RESUPPLY",
        is_hole_in_progress=node.is_hole_in_progress,
        prepare_new_task=node.prepare_new_navigation_task,
    )
    return node, gate, routes, switch


def test_holds_crossing_then_switches_without_sending_old_final_goal():
    node, _, routes, switch = make_switch()
    occupy = routes[NavigationTask.OCCUPY_CENTER]
    resupply = routes[NavigationTask.RESUPPLY]
    switch.tick_once()
    assert node.blackboard.hole_entry_side == "A"
    node.blackboard.navigation_task = NavigationTask.RESUPPLY
    for _ in range(3):
        switch.tick_once()
        assert switch.active_task == NavigationTask.OCCUPY_CENTER
    occupy.start_plan.assert_called_once()
    resupply.start_plan.assert_not_called()

    occupy.pass_result = NavigationResult.SUCCEEDED
    switch.tick_once()
    assert not node.blackboard.hole_in_progress
    occupy.final.update.assert_not_called()
    switch.tick_once()
    assert switch.active_task == NavigationTask.RESUPPLY
    assert node.blackboard.hole_entry_side == "B"
    occupy.final.update.assert_not_called()
    resupply.start_pass.assert_called_once()

    # 回血完成后再次进入占点，三个动作都必须重新执行。
    resupply.pass_result = NavigationResult.SUCCEEDED
    switch.tick_once()
    switch.tick_once()
    resupply.final.update.assert_called_once()
    node.blackboard.navigation_task = NavigationTask.OCCUPY_CENTER
    occupy.entry_side = "B"
    occupy.pass_result = NavigationResult.RUNNING
    for _ in range(3):
        switch.tick_once()
    assert node.blackboard.hole_entry_side == "B"
    assert occupy.start_plan.call_count == 2
    assert occupy.start_entry.call_count == 2
    assert occupy.start_pass.call_count == 2


@pytest.mark.parametrize("pending_field", [
    "tunnel_plan_pending", "tunnel_plan_handle", "hole_goal_pending", "hole_goal_handle",
])
def test_waits_for_old_requests_before_resetting_and_starting(pending_field):
    node, _, routes, switch = make_switch()
    setattr(node.ros_interface, pending_field, True)
    node.blackboard.hole_entry_side = "B"
    for _ in range(3):
        switch.tick_once()
    routes[NavigationTask.OCCUPY_CENTER].start_plan.assert_not_called()
    assert node.blackboard.hole_entry_side == "B"
    setattr(node.ros_interface, pending_field, None if pending_field.endswith("handle") else False)
    switch.tick_once()
    routes[NavigationTask.OCCUPY_CENTER].start_plan.assert_called_once()


def test_returning_to_old_task_during_cancel_still_resets_it():
    node, gate, routes, switch = make_switch()
    occupy = routes[NavigationTask.OCCUPY_CENTER]
    occupy.entry_result = NavigationResult.RUNNING
    switch.tick_once()
    gate.navigation_stopped = False
    node.blackboard.navigation_task = NavigationTask.RESUPPLY
    switch.tick_once()
    occupy.stop_entry.assert_called_once()
    node.blackboard.navigation_task = NavigationTask.OCCUPY_CENTER
    switch.tick_once()
    occupy.start_plan.assert_called_once()
    gate.navigation_stopped = True
    switch.tick_once()
    assert occupy.start_plan.call_count == 2
    assert occupy.start_entry.call_count == 2
    routes[NavigationTask.RESUPPLY].start_plan.assert_not_called()


def test_failed_crossing_keeps_context_and_does_not_start_another_task():
    node, _, routes, switch = make_switch()
    occupy = routes[NavigationTask.OCCUPY_CENTER]
    switch.tick_once()
    occupy.pass_result = NavigationResult.FAILED
    node.blackboard.navigation_task = NavigationTask.RESUPPLY
    for _ in range(3):
        switch.tick_once()
    assert node.blackboard.hole_in_progress
    assert switch.active_task == NavigationTask.OCCUPY_CENTER
    occupy.start_pass.assert_called_once()
    routes[NavigationTask.RESUPPLY].start_plan.assert_not_called()
    occupy.final.update.assert_not_called()


def test_executor_reentry_resets_the_same_task_before_crossing():
    _, _, routes, switch = make_switch()
    occupy = routes[NavigationTask.OCCUPY_CENTER]
    occupy.entry_result = NavigationResult.RUNNING
    switch.tick_once()
    switch.stop(py_trees.common.Status.INVALID)
    switch.tick_once()
    assert occupy.start_plan.call_count == 2
    assert occupy.start_entry.call_count == 2


def test_stop_still_exits_ordinary_navigation():
    node, _, routes, switch = make_switch()
    occupy = routes[NavigationTask.OCCUPY_CENTER]
    occupy.entry_result = NavigationResult.RUNNING
    switch.tick_once()
    node.blackboard.navigation_task = NavigationTask.STOP
    switch.tick_once()
    assert switch.active_task == NavigationTask.STOP
    assert switch.status == py_trees.common.Status.FAILURE
    occupy.stop_entry.assert_called_once()
