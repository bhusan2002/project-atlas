"""
PROJECT ATLAS — Python Candidate Mission Controller (Level 1).

This starter mirrors the JavaScript controller at a high level. Set command
mode in candidate/atlas.config.json to run it.
"""

import sys
from pathlib import Path

# Allow importing the zero-dependency SDK client from sdk/python/
REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402


def run_mission(client: AtlasClient) -> None:
    env = client.scan_environment()["data"]
    state = client.get_robot_state()["data"]
    print(f"[python-starter] Scenario: {env['scenarioId']} | TCP: {state['endEffectorPose']['position']}")

    target = next((obj for obj in env["objects"] if obj["id"] == "EM-01"),
                  env["objects"][0] if env["objects"] else None)
    if not target:
        print("[python-controller] No manipulable target found.")
        return

    destination = env["destination"]
    source = target["position"]
    source_yaw = target.get("yaw", 0.0)
    workspace = env["workspace"]

    def top_down(position, yaw=0.0):
        return {"position": list(position), "yaw": yaw}

    def solve_safe(position, yaw, seed):
        ik = client.solve_ik(top_down(position, yaw), {"seedJoints": seed})
        if not ik["ok"]:
            return None
        for solution in ik["data"].get("allSolutions", [ik["data"]]):
            joints = solution["joints"]
            check = client.check_collision({"joints": joints}, {"safetyMargin": 0.004})
            if check["ok"] and not check["data"]["colliding"]:
                return joints
        return None

    def find_route(start_xy, goal_xy, yaw, height):
        start = [start_xy[0], start_xy[1], height]
        goal = [goal_xy[0], goal_xy[1], height]
        lanes = [-0.45, 0.45, -0.38, 0.38, -0.55, 0.55,
                 workspace["yMin"] + 0.16, workspace["yMax"] - 0.16, 0.0]
        routes = [[start, goal]]
        for lane in lanes:
            routes.append([start, [start[0], lane, height],
                           [goal[0], lane, height], goal])

        for obstacle in env["obstacles"]:
            center = obstacle["position"]
            if obstacle["type"] == "cylinder":
                clearance = obstacle.get("radius", 0.08) + 0.30
            else:
                clearance = (obstacle.get("size", [0.16, 0.16, 0.16])[0] * 0.5) + 0.30
            for lane_x in (center[0] - clearance, center[0] + clearance):
                lane_x = max(workspace["xMin"] + 0.12,
                             min(workspace["xMax"] - 0.12, lane_x))
                routes.append([start, [lane_x, start[1], height],
                               [lane_x, goal[1], height], goal])

        seed = client.get_joint_positions()["data"]
        for route in routes:
            previous = list(seed)
            solved = []
            safe = True
            for point in route:
                joints = solve_safe(point, yaw, seed)
                if joints is None:
                    safe = False
                    break
                swept = client.check_collision(
                    {"fromJoints": previous, "toJoints": joints},
                    {"safetyMargin": 0.004},
                )
                if not swept["ok"] or swept["data"]["colliding"]:
                    safe = False
                    break
                solved.append(joints)
                previous = joints
                seed = joints
            if safe:
                return solved
        return None

    def execute_route(route):
        if route is None:
            return False
        for joints in route:
            moved = client.move_joints(joints, {"speedScale": 1.0})
            if not moved["ok"]:
                return False
        return True

    tcp = client.get_end_effector_pose()["data"]["position"]
    approach = None
    for height in (0.34, 0.38, 0.42, 0.55, 0.65, 0.75, 0.85, 0.95):
        route = find_route(tcp, [source[0], source[1]], source_yaw, height)
        if route:
            approach = route
            break
    if not execute_route(approach):
        print("[python-controller] No collision-free approach to source.")
        return

    lift_z = max(source[2] + 0.16, 0.24)
    if not client.move_to_pose(top_down([source[0], source[1], lift_z], source_yaw),
                               {"mode": "joint", "speedScale": 1.0})["ok"]:
        print("[python-controller] Failed to lift above source.")
        return
    if not client.move_to_pose(top_down(source, source_yaw),
                               {"mode": "linear", "speedScale": 1.0})["ok"]:
        print("[python-controller] Failed to descend to source.")
        return

    grasped = False
    for attempt in range(1, 4):
        close = client.close_gripper()
        inspection = client.inspect_gripper()
        if close["ok"] and inspection["data"]["holdingObjectId"] == target["id"]:
            grasped = True
            break
        if close["code"] == "GRIPPER_SLIP_FAULT":
            client.open_gripper()
            measured = client.get_object_pose(target["id"])
            if measured["ok"]:
                p = measured["data"]["position"]
                yaw = measured["data"].get("yaw", source_yaw)
                client.move_to_pose(top_down([p[0], p[1], p[2] + 0.16], yaw),
                                    {"mode": "joint", "speedScale": 1.0})
                client.move_to_pose(top_down(p, yaw),
                                    {"mode": "linear", "speedScale": 1.0})
        else:
            break
    if not grasped:
        print("[python-controller] Grasp failed after retries.")
        return

    if not client.move_to_pose(top_down([source[0], source[1], lift_z], source_yaw),
                               {"mode": "linear", "speedScale": 1.0})["ok"]:
        print("[python-controller] Failed held-object lift.")
        return

    tcp = client.get_end_effector_pose()["data"]["position"]
    destination_xy = destination["position"]
    transport = None
    for height in (0.55, 0.65, 0.75, 0.85, 0.95, 1.05):
        route = find_route(tcp, [destination_xy[0], destination_xy[1]],
                           source_yaw, height)
        if route:
            transport = route
            break
    if not execute_route(transport):
        print("[python-controller] No collision-free held-object route.")
        return

    destination_lift_z = max(destination_xy[2] + 0.16, 0.24)
    if not client.move_to_pose(
        top_down([destination_xy[0], destination_xy[1], destination_lift_z], source_yaw),
        {"mode": "joint", "speedScale": 1.0},
    )["ok"]:
        print("[python-controller] Failed destination approach.")
        return
    if not client.move_to_pose(top_down(destination_xy, source_yaw),
                               {"mode": "linear", "speedScale": 1.0})["ok"]:
        print("[python-controller] Failed destination descent.")
        return
    if not client.open_gripper()["ok"]:
        print("[python-controller] Failed to release object.")
        return
    client.move_to_pose(
        top_down([destination_xy[0], destination_xy[1], destination_lift_z], source_yaw),
        {"mode": "linear", "speedScale": 1.0},
    )

    print("[python-controller] Mission status:", client.get_mission_status()["data"])


if __name__ == "__main__":
    atlas = AtlasClient()
    run_mission(atlas)
