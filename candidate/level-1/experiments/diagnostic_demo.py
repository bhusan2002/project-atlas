"""
PROJECT ATLAS — Low-Level Diagnostic Demo (Python)

Run with: `npm run diagnostic:py`

Demonstrates individual low-level tool calls from Python (sensing, IK,
collision checking, and one safe mid-air test move) without implementing
the full pick-and-place mission controller.
"""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402


def main() -> None:
    client = AtlasClient()
    print("=== PROJECT ATLAS — Low-Level Diagnostic (Python) ===\n")

    state = client.get_robot_state()["data"]
    print("1. Initial TCP position:", [round(v, 4) for v in state["endEffectorPose"]["position"]])
    print("   Initial joints (rad):", [round(v, 4) for v in state["joints"]])

    env = client.scan_environment()["data"]
    print("\n2. Environment scan:", env["scenarioName"])
    print("   Objects:", [f"{o['id']} @ {o['position']}" for o in env["objects"]])
    print("   Destination:", env["destination"]["id"], "@", env["destination"]["position"])
    print("   Obstacles:", len(env["obstacles"]))

    pose = client.create_top_down_pose([0.42, 0.0, 0.45], 0.0)
    ik = client.solve_ik(pose)
    if ik["ok"]:
        print(f"\n3. IK check for [0.42, 0.00, 0.45]: OK ({len(ik['data']['allSolutions'])} valid branches)")
        col = client.check_collision({
            "fromJoints": client.get_joint_positions()["data"],
            "toJoints": ik["data"]["joints"],
        })
        print(f"4. Swept collision check: colliding={col['data']['colliding']}, minClearance={col['data']['minClearance']:.4f} m")
        mv = client.move_joints(ik["data"]["joints"], {"speedScale": 0.6})
        print("5. Diagnostic move:", "OK" if mv["ok"] else mv["message"])

    print("6. Gripper status:", client.inspect_gripper()["data"])
    client.reset_simulation({"seed": 42})
    print("7. Reset complete. Sim time:", client.get_robot_state()["data"]["simTime"], "s")


if __name__ == "__main__":
    main()
