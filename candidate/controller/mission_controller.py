"""
PROJECT ATLAS — Python Mission Controller (Level 1)

Pick-and-place of the target Energy Module from Source Station A to Processing
Station B. Nothing about a scenario is hard-coded: the object, destination,
platforms and obstacles are all read from scanEnvironment()/getObjectPose(),
and every move is collision-checked (swept, incl. the carried box) before it
is executed.

Mission phases
--------------
1. Sense      - read target object pose (possibly with bounded sensor noise).
2. Pick plan  - IK for a top-down grasp at the object centre + a hover pose above.
3. Transfer   - Lazy-PRM route (candidate/strategies/path_planner.py) home -> hover.
4. Grasp      - descend, closeGripper(); on GRIPPER_SLIP_FAULT open and retry;
                on OBJECT_NOT_IN_RANGE re-sense and re-approach.
5. Calibrate  - once held, the simulator reports the TRUE object pose, so the
                real TCP->object offset is measured and used to cancel the
                sensor bias when placing (no extra XY bias under noise).
6. Transfer   - lift, Lazy-PRM route with the box attached, descend.
7. Release    - openGripper() a few mm above the platform, verify mission status.
"""

import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))
sys.path.insert(0, str(REPO_ROOT / "candidate" / "strategies"))

from atlas_client import AtlasClient  # noqa: E402
from path_planner import Planner, wrap_yaw_square  # noqa: E402

SPEED = 1.0                     # max allowed speedScale (<= 1.0)
# Pre-grasp hover heights above the grasp point. The final pick approach is kept vertical
# because unheld modules are NOT in the collision model (packages/collision-engine), so the
# planner could otherwise sweep the jaws through the module. 0.06 m keeps the jaw tips
# ~2 cm above the module top.
HOVER_OFFSETS = [0.06, 0.08, 0.10, 0.14, 0.18, 0.24, 0.30]
GRASP_Z_OFFSETS = [0.0, 0.008, 0.016]            # grasp tolerance is 28 mm in Z
RELEASE_CLEARANCE = 0.006       # object bottom this far above platform at release (<45 mm)
MAX_GRASP_ATTEMPTS = 4


def log(msg: str) -> None:
    print(f"[controller] {msg}", flush=True)


class MissionError(RuntimeError):
    pass


class Mission:
    def __init__(self, client: AtlasClient) -> None:
        self.c = client
        self.env = client.scan_environment()["data"]
        self.planner = Planner(client, self.env["workspace"])

    # ---------------------------------------------------------------- helpers
    def joints(self):
        return list(self.c.get_joint_positions()["data"])

    def tcp(self):
        return list(self.c.get_end_effector_pose()["data"]["position"])

    def move(self, q, label: str) -> None:
        r = self.c.move_joints(list(q), {"speedScale": SPEED})
        if not r.get("ok"):
            raise MissionError(f"move '{label}' failed: {r.get('code')} {r.get('message')}")

    def follow(self, path, label: str) -> None:
        for i, q in enumerate(path):
            self.move(q, f"{label}[{i}]")

    def approach_pair(self, xyz, yaw, seed):
        """Find (contact_q, hover_q) so that contact and the vertical hover<->contact
        segment are collision-free. Returns the lowest feasible hover."""
        contact = self.planner.best_free_ik(xyz, yaw, seed, margin=0.0)
        if contact is None:
            return None, None
        for h in HOVER_OFFSETS:
            hover_xyz = [xyz[0], xyz[1], xyz[2] + h]
            hover = self.planner.best_free_ik(hover_xyz, yaw, contact)
            if hover is not None and self.planner.seg_free(hover, contact, 0.0):
                return contact, hover
        return contact, None

    def route(self, goal_q, yaw, label: str, extra_nodes=()) -> None:
        start = self.joints()
        path = self.planner.plan(start, goal_q, yaw, SPEED, extra_nodes)
        if path is None:
            raise MissionError(f"no collision-free route found for '{label}'")
        log(f"{label}: {len(path)} segment(s)")
        self.follow(path, label)

    # ------------------------------------------------------------------ phases
    def pick(self, obj_id: str):
        for attempt in range(1, MAX_GRASP_ATTEMPTS + 1):
            pose = self.c.get_object_pose(obj_id)["data"]
            obj_xyz, yaw = pose["position"], wrap_yaw_square(pose.get("yaw", 0.0))
            unc = pose.get("uncertainty") or {}
            log(f"sensed {obj_id} at {[round(v, 4) for v in obj_xyz]} yaw={yaw:.3f} "
                f"(noise<= {unc.get('maxPositionError', 0)} m)")

            contact = hover = None
            for dz in GRASP_Z_OFFSETS:
                grasp_xyz = [obj_xyz[0], obj_xyz[1], obj_xyz[2] + dz]
                contact, hover = self.approach_pair(grasp_xyz, yaw, self.joints())
                if hover is not None:
                    break
            if hover is None:
                raise MissionError("no collision-free grasp approach found")

            self.route(hover, yaw, "to-pick-hover")
            self.move(contact, "descend-to-grasp")

            # Close and verify; transient slip -> open jaws and retry in place
            for _ in range(MAX_GRASP_ATTEMPTS):
                r = self.c.close_gripper()
                g = self.c.inspect_gripper()["data"]
                if r.get("ok") and g.get("holdingObjectId") == obj_id:
                    log(f"grasped {obj_id} (quality={g.get('graspQuality')})")
                    return yaw, hover
                code = r.get("code")
                log(f"grasp failed: {code} - {r.get('message')}")
                self.c.open_gripper()
                if code != "GRIPPER_SLIP_FAULT":
                    break  # out of range etc. -> re-sense and re-approach
            self.move(hover, "retreat-after-failed-grasp")
        raise MissionError(f"could not grasp {obj_id}")

    def place(self, obj_id: str, yaw: float, pick_hover) -> None:
        dest = self.env["destination"]
        # Calibrate: while held, getObjectPose reports the true pose (no sensor noise)
        held = self.c.get_object_pose(obj_id)["data"]
        tcp = self.tcp()
        off = [held["position"][i] - tcp[i] for i in range(3)]
        log(f"measured TCP->object offset {[round(v * 1000, 1) for v in off]} mm")

        size_z = held["size"][2]
        surface_z = dest.get("surfaceZ", dest["position"][2] - size_z / 2)
        obj_target = [dest["position"][0], dest["position"][1], surface_z + size_z / 2 + RELEASE_CLEARANCE]
        tcp_target = [obj_target[i] - off[i] for i in range(3)]

        # Box is now attached: previous collision results no longer apply
        self.planner.reset_cache()

        # Level 2 optimisation: no separate "lift" and "descend" commands. The planner goes
        # straight from the grasp pose to the release pose when that swept segment (arm +
        # carried box vs. platforms/obstacles) is clear; otherwise the pick hover, place
        # hover and sampled vias are offered as optional waypoints. Each skipped waypoint
        # saves 0.15 s overhead plus an accel/decel stop.
        contact, hover = self.approach_pair(tcp_target, yaw, self.joints())
        if contact is None:
            raise MissionError("no collision-free release pose found")
        extras = [pick_hover] + ([hover] if hover is not None else [])
        self.route(contact, yaw, "to-release", extras)

        r = self.c.open_gripper()
        if not r.get("ok"):
            raise MissionError(f"release failed: {r.get('code')} {r.get('message')}")
        log(f"released at {r['data'].get('position')} drop={r['data'].get('dropHeight')}")

    def run(self):
        dest = self.env["destination"]
        obj_id = dest.get("targetObjectId") or self.env["objects"][0]["id"]
        log(f"scenario={self.env['scenarioId']} target={obj_id} "
            f"obstacles={[o['id'] for o in self.env.get('obstacles', [])]}")
        g = self.c.inspect_gripper()["data"]
        if g.get("state") != "open":
            self.c.open_gripper()
        yaw, pick_hover = self.pick(obj_id)
        self.place(obj_id, yaw, pick_hover)
        status = self.c.get_mission_status()["data"]
        log(f"mission success={status['success']} reason={status.get('reason')} "
            f"planner={self.planner.stats}")
        return status


def run_mission(client: AtlasClient) -> None:
    Mission(client).run()


if __name__ == "__main__":
    atlas = AtlasClient()
    try:
        run_mission(atlas)
    except MissionError as exc:
        log(f"MISSION ERROR: {exc}")
        sys.exit(1)
