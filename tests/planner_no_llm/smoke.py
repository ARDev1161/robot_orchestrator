"""Synthetic map and typed goal; production aggregator/gateway; real solver; no execution."""
import contextlib
import os
import pathlib
import re
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from plansys2_msgs.srv import GetPlan, GetProblem
from std_msgs.msg import String

FIXTURE = """(define (problem ci_two_rooms)
  (:domain mobile_robot_extended)
  (:objects bot - robot hall kitchen - location)
  (:init (at bot hall) (= (cost) 0))
  (:goal (and (at bot hall)))
)"""
GOAL = "(and (at bot kitchen))"
BAD = "(and (at bot no_such_room))"


def goal_clause(problem):
    marker = re.search(r"\(\s*:goal\b", problem, flags=re.IGNORECASE)
    if not marker:
        return []
    depth = 1
    for i in range(marker.end(), len(problem)):
        depth += (problem[i] == "(") - (problem[i] == ")")
        if depth == 0:
            return re.findall(r"[()]|[^()\s]+", problem[marker.end():i].lower())
    raise AssertionError("unbalanced PDDL goal")


def pddl_tokens(text):
    return re.findall(r"[()]|[^()\s]+", text.lower())


EXPECTED = pddl_tokens(GOAL)
INITIAL = pddl_tokens("(and (at bot hall))")
MOVE = pddl_tokens("(move bot hall kitchen)")


def until(node, condition, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    raise AssertionError("deadline expired: " + condition.__name__)


def call(node, service, request):
    assert service.wait_for_service(timeout_sec=25), service.srv_name
    future = service.call_async(request)
    until(node, future.done, 30)
    return future.result()


def scenario(build, domain, folder):
    processes = []

    def start(label, *command):
        log = folder / (label + ".log")
        with log.open("wb") as stream:
            process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        processes.append((process, log))

    node = rclpy.create_node("planner_no_llm_ci")
    started = time.monotonic()
    try:
        problem = folder / "fixture.pddl"
        start("aggregator", str(build / "pddl_aggregator"), "--ros-args",
              "-p", f"domain_file:={domain}", "-p", f"problem_output_file:={problem}")
        maps = node.create_publisher(String, "/pddl/map", 10)
        snapshots = []
        statuses = []
        node.create_subscription(String, "/pddl/problem", lambda msg: snapshots.append(msg.data), 10)
        node.create_subscription(String, "/robot_planner/goal_status",
                                 lambda msg: statuses.append(msg.data), 10)
        until(node, lambda: maps.get_subscription_count() == 1 and
              node.count_publishers("/pddl/problem") == 1)
        maps.publish(String(data=FIXTURE))
        until(node, lambda: bool(snapshots) and problem.is_file())
        assert "ci_two_rooms" in snapshots[-1] and "(at bot hall)" in snapshots[-1], snapshots
        print("PASS: fixture /pddl/map -> aggregator -> /pddl/problem", flush=True)

        start("plansys2", "ros2", "launch", "plansys2_bringup",
              "plansys2_bringup_launch_monolithic.py",
              f"model_file:={domain}", f"problem_file:={problem}", "respawn:=false")
        state = node.create_client(GetProblem, "/problem_expert/get_problem")
        initial = call(node, state, GetProblem.Request())
        assert initial.success and goal_clause(initial.problem) == INITIAL, initial

        start("gateway", str(build / "goal_gateway"))
        goals = node.create_publisher(String, "/robot_planner/goal", 10)
        until(node, lambda: goals.get_subscription_count() == 1 and
              node.count_publishers("/robot_planner/goal_status") == 1)
        goals.publish(String(data=" "))
        until(node, lambda: bool(statuses))
        assert statuses == ["rejected: empty goal"], statuses
        print("PASS: empty goal rejected", flush=True)

        goals.publish(String(data=GOAL))
        until(node, lambda: len(statuses) >= 3)
        assert statuses[1:] == [f"submitted: {GOAL}", f"accepted: {GOAL}"], statuses
        current = call(node, state, GetProblem.Request())
        assert current.success and goal_clause(current.problem) == EXPECTED, current
        print("PASS: gateway submitted/accepted; Problem Expert holds the requested goal", flush=True)
        planner = node.create_client(GetPlan, "/planner/get_plan")
        result = call(node, planner, GetPlan.Request(domain=domain.read_text(), problem=current.problem))
        assert result.success, result.error_info
        actions = [pddl_tokens(step.action) for step in result.plan.items]
        assert MOVE in actions, actions
        print(f"PASS: PlanSys2 produced {actions}; not executed ({time.monotonic()-started:.1f}s)", flush=True)

        goals.publish(String(data=BAD))
        until(node, lambda: len(statuses) >= 5)
        assert statuses[3:] == [f"submitted: {BAD}", "rejected: setGoal failed"], statuses
        after = call(node, state, GetProblem.Request())
        assert after.success, after.error_info
        actual = goal_clause(after.problem)
        if "--expect-lost" in sys.argv[3:]:
            assert actual in ([], ["(", ")"], ["(", "and", ")"]), actual
            print("CONTROL: rejected undeclared room and erased the prior goal", flush=True)
            return
        assert actual == EXPECTED, actual
        retry = call(node, planner, GetPlan.Request(domain=domain.read_text(), problem=after.problem))
        assert retry.success, retry.error_info
        assert [pddl_tokens(x.action) for x in retry.plan.items] == actions
        print("PASS: rejected undeclared room, preserved goal and reproduced plan", flush=True)
    finally:
        node.destroy_node()
        for process, _ in reversed(processes):
            if process.poll() is None:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGTERM)
        for process, log in reversed(processes):
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
            print(f"--- {log.name} ---\n{log.read_text(errors='replace')[-10000:]}", flush=True)


if __name__ == "__main__":
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as work:
            scenario(pathlib.Path(sys.argv[1]).resolve(), pathlib.Path(sys.argv[2]).resolve(), pathlib.Path(work))
    finally:
        rclpy.shutdown()
