"""Fit a continuous top-face pushing path to the loaded box's physical hinge."""

import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from box_grip_plan import arm_home, finger_points_in_flange
from cooperative_scene import ARM_PATHS, LID
from motion import CollisionScene, MotionError, Piper, Planner, apply, pose
from pxr import Usd, UsdGeom
from scipy.spatial.transform import Rotation

PUSH_GAP_M = 0.004
READY_CLEARANCE_M = 0.012


def lid_rotation(angle_deg):
    return Rotation.from_euler("x", -angle_deg, degrees=True).as_matrix()


def lid_target(angle, initial_angle, pivot, contact, pitch_range, jaw_sign, finger_points, clearance=0.0):
    lid = lid_rotation(angle)
    outside = lid[:, 2]
    pitch = np.deg2rad(np.interp(angle, [0, initial_angle], pitch_range))
    direction = np.array([0.0, -np.cos(pitch), np.sin(pitch)])
    jaw = np.array([jaw_sign, 0.0, 0.0])
    attitude = np.column_stack((jaw, np.cross(direction, jaw), direction))
    # Keep the tangential anchor fixed as the supporting vertex changes.
    tip = finger_points[finger_points[:, 2] > finger_points[:, 2].max() - 0.004].mean(axis=0)
    inward = -(attitude.T @ outside)
    pad = tip + inward * (np.max(finger_points @ inward) - tip @ inward)
    flange = pivot + lid @ (contact - pivot) + clearance * outside - attitude @ pad
    return flange, attitude, outside


def generate(stage, params):
    initial = params["initial_open_deg"]
    if initial < 5.0:
        raise ValueError("Build the lid sweep on an open-box scene.")
    robot = Piper(stage, ARM_PATHS[1])
    scene = CollisionScene(stage, robot, source=LID, source_floor="")
    planner = Planner(robot, scene)
    home = arm_home(stage, robot.root)
    fingers = finger_points_in_flange(stage, robot, home, PUSH_GAP_M)
    pivot = np.array(params["world_hinge_pivot_m"])
    closed = np.array(params["world_from_closed_lid"])
    plate = stage.GetPrimAtPath(LID + "/HandlingCollisions/Plate")
    local_plate = np.linalg.inv(pose(stage, LID)) @ pose(stage, plate.GetPath())
    surface = apply(closed @ local_plate, np.array(UsdGeom.Mesh(plate).GetPointsAttr().Get()))
    top = surface[:, 2].max()
    lid_indices = [i for i, value in enumerate(scene.fixture) if value[0].owner == LID]

    def put_lid(angle):
        rotation = lid_rotation(angle)
        world = closed.copy()
        world[:3, :3] = rotation @ closed[:3, :3]
        world[:3, 3] = pivot + rotation @ (closed[:3, 3] - pivot)
        for index in lid_indices:
            shape = scene.fixture[index][0]
            placed = scene.placed(shape, world)
            scene.fixture[index] = scene.obstacles[index] = placed
            scene.bounds_min[index], scene.bounds_max[index] = placed[2:]

    viable = []
    blocked = Counter()
    for x in (0.325, 0.299, 0.353, 0.367, 0.287):
        for y in (-0.046, -0.022, -0.069, -0.088):
            contact = np.array([x, y, top])
            for end_pitch in (-72.0, -83.0, -61.0):
                for start_pitch in (-8.0, 7.0, 21.0, -21.0):
                    pitches = (end_pitch, start_pitch)
                    for jaw_sign in (-1.0, 1.0):
                        kwargs = (initial, pivot, contact, pitches, jaw_sign, fingers)
                        put_lid(initial)
                        try:
                            phase = "approach"
                            ready_xyz, ready_attitude, _ = lid_target(
                                initial, *kwargs, clearance=READY_CLEARANCE_M
                            )
                            ready = robot.solve(ready_xyz, ready_attitude, home)
                            scene.require_clear(ready, PUSH_GAP_M)
                            xyz, attitude, _ = lid_target(initial, *kwargs)
                            start = robot.solve(xyz, attitude, ready)
                            scene.require_clear(start, PUSH_GAP_M, fingers_touch=True)
                            phase = "seated"
                            put_lid(0.0)
                            xyz, attitude, _ = lid_target(0.0, *kwargs)
                            end = robot.solve(xyz, attitude, start)
                            scene.require_clear(end, PUSH_GAP_M, fingers_touch=True)
                        except MotionError as error:
                            blocked[(phase, str(error))] += 1
                            continue
                        try:
                            q = start
                            for angle in np.linspace(initial, 0.0, 26)[1:]:
                                phase = f"{angle:.1f} degrees"
                                put_lid(angle)
                                xyz, attitude, _ = lid_target(angle, *kwargs)
                                q = robot.solve(xyz, attitude, q)
                                scene.require_clear(q, PUSH_GAP_M, fingers_touch=True)
                        except MotionError as error:
                            blocked[(phase, str(error))] += 1
                            continue
                        put_lid(initial)
                        route = None
                        for back, rise in (
                            (0, 0),
                            (0.045, 0.065),
                            (0.085, 0.080),
                            (0.065, 0.12),
                            (0.10, 0.15),
                            (0.080, 0.035),
                        ):
                            try:
                                if back:
                                    via = robot.solve(ready_xyz + [0, back, rise], ready_attitude, ready)
                                    planner.joint(home, via, PUSH_GAP_M)
                                    planner.joint(via, ready, PUSH_GAP_M)
                                    route = [via.tolist(), ready.tolist()]
                                else:
                                    planner.joint(home, ready, PUSH_GAP_M)
                                    route = [ready.tolist()]
                            except MotionError as error:
                                blocked[("free-space", str(error))] += 1
                                continue
                            break
                        if route is None:
                            continue
                        viable.append(
                            {
                                "contact_closed_world_m": contact.tolist(),
                                "pitch_closed_open_deg": list(pitches),
                                "jaw_direction_x": jaw_sign,
                                "approach_joints_rad": route,
                            }
                        )
                        print(viable[-1], flush=True)
                        if len(viable) >= 4:
                            return viable
    if not viable:
        for (phase, error), count in blocked.most_common(12):
            print(f"{count} at {phase}: {error}", flush=True)
        raise MotionError("No ordinary wrist attitude could maintain a checked path across the lid travel.")
    return viable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(args.scene))
    params = json.loads(args.scene.with_name("model_parameters.json").read_text())
    fitted = generate(stage, params)
    with args.output.open("x") as stream:
        json.dump(fitted, stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
