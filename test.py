import os
import math
import time

import pybullet as p
import pybullet_data

USE_FIXED_BASE = True

# Franka default "home/ready" pose (rad) — not all zeros
FRANKA_DEFAULT_Q = {
    "panda_joint1": 0.0,
    "panda_joint2": -0.78539816339,   # -45°
    "panda_joint3": 0.0,
    "panda_joint4": -2.35619449019,   # -135°
    "panda_joint5": 0.0,
    "panda_joint6": 1.57079632679,    # 90°
    "panda_joint7": 0.78539816339,    # 45°
}

def joint_index_by_name(body_id, joint_name: str):
    for jj in range(p.getNumJoints(body_id)):
        if p.getJointInfo(body_id, jj)[1].decode("utf-8") == joint_name:
            return jj
    return None

def get_joint_limits(body_id, jid, fallback_lo, fallback_hi):
    info = p.getJointInfo(body_id, jid)
    lo, hi = float(info[8]), float(info[9])
    # Sometimes PyBullet returns invalid/huge limits
    if lo >= hi or abs(lo) > 1e9 or abs(hi) > 1e9:
        return fallback_lo, fallback_hi
    return lo, hi

def main():
    # ✅ Absolute folder of this script (~/TidyVerse_urdf/Franka)
    HERE = os.path.dirname(os.path.abspath(__file__))

    # ✅ URDF is in the same folder as test.py
    URDF_PATH = os.path.join(HERE, "tidyverse.urdf")
    print("[info] HERE =", HERE)
    print("[info] URDF_PATH =", URDF_PATH)
    if not os.path.exists(URDF_PATH):
        raise FileNotFoundError(f"URDF not found next to test.py: {URDF_PATH}")

    # ---- PyBullet init ----
    p.connect(p.GUI)
    p.resetSimulation()
    p.setGravity(0, 0, -9.81)

    # Search paths: plane + current folder + meshes
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setAdditionalSearchPath(HERE)
    p.setAdditionalSearchPath(os.path.join(HERE, "meshes"))
    p.setAdditionalSearchPath(os.path.join(HERE, "meshes", "visual"))
    p.setAdditionalSearchPath(os.path.join(HERE, "meshes", "collision"))

    # Ground
    plane_path = os.path.join(pybullet_data.getDataPath(), "plane.urdf")
    p.loadURDF(plane_path)

    # Load robot
    robot = p.loadURDF(
        URDF_PATH,
        basePosition=[0, 0, 0.0],
        baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
        useFixedBase=USE_FIXED_BASE,
        flags=p.URDF_USE_INERTIA_FROM_FILE
    )

    # ---- Joints we control with 11 sliders ----
    base_joints = ["world_to_base_x", "base_x_to_base_y", "base_y_to_base"]
    panda_joints = [
        "panda_joint1","panda_joint2","panda_joint3",
        "panda_joint4","panda_joint5","panda_joint6","panda_joint7"
    ]
    master_name = "robotiq_85_left_knuckle_joint"
    joint_names_11 = base_joints + panda_joints + [master_name]

    # Validate existence
    missing = [jn for jn in joint_names_11 if joint_index_by_name(robot, jn) is None]
    if missing:
        print("\n=== Available joints in this URDF ===")
        for jj in range(p.getNumJoints(robot)):
            print(jj, p.getJointInfo(robot, jj)[1].decode("utf-8"))
        raise RuntimeError(f"\nMissing joints: {missing}\n"
                           f"Fix joint names or URDF before continuing.\n")

    # ---- Robotiq mimic (your exact style) ----
    master_j = joint_index_by_name(robot, master_name)

    mimic_rules = [
        ("robotiq_85_right_knuckle_joint",        1.0, 0.0),
        ("robotiq_85_left_inner_knuckle_joint",   1.0, 0.0),
        ("robotiq_85_right_inner_knuckle_joint",  1.0, 0.0),
        ("robotiq_85_left_finger_tip_joint",     -1.0, 0.0),
        ("robotiq_85_right_finger_tip_joint",    -1.0, 0.0),
    ]

    mimic = []
    for name, mul, off in mimic_rules:
        jid = joint_index_by_name(robot, name)
        if jid is not None:
            mimic.append((jid, mul, off))
        else:
            print(f"[warn] mimic joint not found (skip): {name}")

    # ---- Reset robot to a sane default pose ----
    # base virtual joints
    p.resetJointState(robot, joint_index_by_name(robot, "world_to_base_x"), 0.0)
    p.resetJointState(robot, joint_index_by_name(robot, "base_x_to_base_y"), 0.0)
    p.resetJointState(robot, joint_index_by_name(robot, "base_y_to_base"), 0.0)

    # franka
    for jn in panda_joints:
        p.resetJointState(robot, joint_index_by_name(robot, jn), FRANKA_DEFAULT_Q[jn])

    # gripper slightly open
    g0 = 0.2
    p.resetJointState(robot, master_j, g0)
    for jid, mul, off in mimic:
        p.resetJointState(robot, jid, mul * g0 + off)

    # ---- Create 11 sliders ----
    sliders = {}
    sliders["world_to_base_x"] = p.addUserDebugParameter("base_x (m)", -2.0, 2.0, 0.0)
    sliders["base_x_to_base_y"] = p.addUserDebugParameter("base_y (m)", -2.0, 2.0, 0.0)
    sliders["base_y_to_base"] = p.addUserDebugParameter("base_yaw (rad)", -math.pi, math.pi, 0.0)

    for jn in panda_joints:
        jid = joint_index_by_name(robot, jn)
        lo, hi = get_joint_limits(robot, jid, -math.pi, math.pi)
        init = max(lo, min(hi, FRANKA_DEFAULT_Q[jn]))
        sliders[jn] = p.addUserDebugParameter(f"{jn} (rad)", lo, hi, init)

    g_lo, g_hi = get_joint_limits(robot, master_j, 0.0, 0.80285)
    sliders[master_name] = p.addUserDebugParameter("gripper_open_close (rad)", g_lo, g_hi, g0)

    # ---- Control params ----
    base_force = 2000
    arm_force = 200
    grip_force = 200

    # ---- Main loop ----
    while p.isConnected():
        # base
        bx = p.readUserDebugParameter(sliders["world_to_base_x"])
        by = p.readUserDebugParameter(sliders["base_x_to_base_y"])
        yaw = p.readUserDebugParameter(sliders["base_y_to_base"])

        p.setJointMotorControl2(robot, joint_index_by_name(robot, "world_to_base_x"),
                                p.POSITION_CONTROL, targetPosition=bx, force=base_force)
        p.setJointMotorControl2(robot, joint_index_by_name(robot, "base_x_to_base_y"),
                                p.POSITION_CONTROL, targetPosition=by, force=base_force)
        p.setJointMotorControl2(robot, joint_index_by_name(robot, "base_y_to_base"),
                                p.POSITION_CONTROL, targetPosition=yaw, force=base_force)

        # franka
        for jn in panda_joints:
            q = p.readUserDebugParameter(sliders[jn])
            p.setJointMotorControl2(robot, joint_index_by_name(robot, jn),
                                    p.POSITION_CONTROL, targetPosition=q, force=arm_force)

        # gripper master + mimic
        g = p.readUserDebugParameter(sliders[master_name])
        p.setJointMotorControl2(robot, master_j, p.POSITION_CONTROL, targetPosition=g, force=grip_force)

        for jid, mul, off in mimic:
            p.setJointMotorControl2(robot, jid, p.POSITION_CONTROL,
                                    targetPosition=mul * g + off, force=grip_force)

        p.stepSimulation()
        time.sleep(1.0 / 240.0)

if __name__ == "__main__":
    main()