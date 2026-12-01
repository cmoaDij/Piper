"""Geometry and kinematic checks for opposing, two-arm contact on the box body."""

import itertools

import numpy as np
from cooperative_scene import ARM_PATHS, BODY_EXTRACT_M, BOX, DESTINATION_DELTA_Y_M
from motion import CollisionScene, MotionError, Piper, apply, collision_ancestor, pose
from pxr import Usd, UsdGeom
from scipy.spatial.transform import Rotation

GAP_M = 0.042
PAD_X_M = 0.325
BODY_SIDE_Y_M = (-0.1145, 0.0145)


def arm_home(stage, path):
    return np.deg2rad(
        [
            stage.GetAttributeAtPath(f"{path}/joints/joint{i}.state:angular:physics:position").Get()
            for i in range(1, 7)
        ]
    )


def define_attitude(sign, pitch, roll):
    pitch = np.deg2rad(pitch)
    tool_axis = np.array([0.0, sign * np.cos(pitch), np.sin(pitch)])
    jaw_axis = np.array([sign, 0.0, 0.0])
    axes = np.column_stack((jaw_axis, np.cross(tool_axis, jaw_axis), tool_axis))
    return axes @ Rotation.from_euler("z", roll, degrees=True).as_matrix()


def finger_points_in_flange(stage, robot, home, gap):
    flange_from_world = np.linalg.inv(robot.flange(home))
    predicted = robot.bodies(home, gap)
    vertices = []
    for path in sorted(robot.fingers):
        owner = stage.GetPrimAtPath(path)
        world_from_owner = pose(stage, path)
        for prim in Usd.PrimRange(owner, Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh) or not collision_ancestor(prim):
                continue
            local = np.linalg.inv(world_from_owner) @ pose(stage, prim.GetPath())
            points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())
            vertices.append(apply(flange_from_world @ predicted[path] @ local, points))
    if not vertices:
        raise MotionError(f"Cannot calibrate the contact face of {robot.root}.")
    return np.concatenate(vertices)


def leading_pad(points, attitude, inward):
    projection = points @ attitude.T @ inward
    stripe = points[projection > projection.max() - 0.00012]
    center = stripe.mean(axis=0)
    return center + attitude.T @ inward * (projection.max() - center @ attitude.T @ inward)


def generate_grips(stage):
    by_arm = []
    for index, path in enumerate(ARM_PATHS):
        model = Piper(stage, path)
        shell = CollisionScene(stage, model, source=BOX, source_floor="")
        home = arm_home(stage, path)
        points = finger_points_in_flange(stage, model, home, GAP_M)
        sign = (1.0, -1.0)[index]
        inward = np.array([0.0, sign, 0.0])
        side = BODY_SIDE_Y_M[index]
        seeds = [
            np.deg2rad(angles)
            for angles in (
                (-27, 100, -3, -83, -24, -7),
                (12, 112, -41, -41, 10, 5),
                (-20, 105, -40, -35, -15, 0),
                (15, 119, -62, -50, 12, 0),
                (-25, 136, -70, -74, -20, 0),
            )
        ] + [home]
        acceptable = []
        pitches = (
            (-16.0, -18.0, -20.0, -23.0, -25.0, -27.0, -30.0, -10.0, -12.0)
            if index == 0
            else (-36.0, -40.0, -44.0, -48.0, -52.0, -57.0, -24.0, -27.0, -30.0, -32.0, -22.0, -20.0)
        )
        for z, pitch, roll in itertools.product((0.817, 0.818, 0.816, 0.819), pitches, (0.0, 8.0, -8.0)):
            attitude = define_attitude(sign, pitch, roll)
            pad = leading_pad(points, attitude, inward)
            target = np.array([PAD_X_M, side, z])
            flange = target - attitude @ pad
            standoff = flange - 0.007 * inward
            for seed in seeds:
                try:
                    pre = model.solve(standoff, attitude, seed)
                    shell.require_clear(pre, GAP_M)
                    touch = model.solve(flange + 0.001 * inward, attitude, pre)
                    shell.require_clear(touch, GAP_M, fingers_touch=True)
                    raised = model.solve(flange + np.array([0.0, 0.0, BODY_EXTRACT_M]), attitude, touch)
                    shifted = model.solve(
                        flange + np.array([0.0, DESTINATION_DELTA_Y_M, BODY_EXTRACT_M]), attitude, raised
                    )
                    model.solve(flange + np.array([0.0, DESTINATION_DELTA_Y_M, -0.012]), attitude, shifted)
                except MotionError:
                    continue
                acceptable.append(
                    {
                        "robot": path,
                        "home_joints_rad": home.tolist(),
                        "opposed_sign": sign,
                        "tool_attitude_world": attitude.tolist(),
                        "pad_in_sdk_m": pad.tolist(),
                        "pad_touch_world_m": target.tolist(),
                        "ready_joints_rad": pre.tolist(),
                        "contact_joints_rad": touch.tolist(),
                        "flange_touch_world_m": flange.tolist(),
                        "pitch_deg": pitch,
                        "roll_deg": roll,
                    }
                )
                break
            if len(acceptable) >= 4:
                break
        if not acceptable:
            raise MotionError(f"No collision-checked grip matched the reachable envelope of {path}.")
        by_arm.append(acceptable)
    return by_arm


def main():
    import argparse
    import json
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(args.scene))
    candidates = generate_grips(stage)
    args.output.write_text(json.dumps(candidates, indent=2) + "\n")
    for arm in candidates:
        print(arm[0]["robot"], [(p["pad_touch_world_m"][2], p["pitch_deg"], p["roll_deg"]) for p in arm])


if __name__ == "__main__":
    main()
