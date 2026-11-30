"""Collect and evaluate PhysX demonstrations across different white-table placements."""

import argparse
import json
import os
import subprocess
import sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
from itertools import zip_longest
from pathlib import Path
from queue import Queue

import numpy as np

TASK = Path(__file__).resolve().parent
ROOT = TASK.parents[1]
ISAAC = ROOT / "real2sim/envs/isaac51/bin/python"


def case_list(count, seed, evaluation):
    if count < 2 or count % 2:
        raise ValueError("The case count must be positive and even for balanced transfer directions.")
    per_direction = count // 2
    random = np.random.default_rng(seed)
    cases = []
    for reverse in (False, True):
        units = np.column_stack(
            [
                (random.permutation(per_direction) + random.uniform(0.05, 0.95, per_direction)) / per_direction
                for _ in range(4)
            ]
        )
        if reverse:
            # Keep the occupied yellow lid outside the opposite wrist's
            # descent into the dock while varying both table footprints.
            start = [0.430, 0.218, 0.135, 0.202]
            span = [0.032, 0.034, 0.045, 0.047]
        else:
            # The green cover blocks the free-space lid approach farther left.
            start = [0.436, 0.218, 0.223, 0.205]
            span = [0.026, 0.034, 0.039, 0.013]
        positions = np.asarray(start) + units * span
        if evaluation:
            # The source and the requested placement use spatially separate test bands.
            for i, entry in enumerate(positions):
                if i % 2:
                    entry[1] = 0.252 + 0.010 * units[i, 1]
                    entry[3] = (0.252 + 0.010 * units[i, 3]) if reverse else (0.219 + 0.005 * units[i, 3])
                else:
                    entry[1] = 0.206 + 0.010 * units[i, 1]
                    entry[3] = max(0.195, 0.192 + 0.008 * units[i, 3]) if reverse else (0.199 + 0.005 * units[i, 3])
        direction = "table-to-dock" if reverse else "dock-to-table"
        for i, values in enumerate(positions):
            cases.append(
                {
                    "id": f"{direction}_{i:03d}",
                    "direction": direction,
                    "green_xy_m": values[:2].round(5).tolist(),
                    "yellow_xy_m": values[2:].round(5).tolist(),
                }
            )
    return cases


def interleave_directions(cases):
    outgoing = [item for item in cases if item["direction"] == "dock-to-table"]
    incoming = [item for item in cases if item["direction"] == "table-to-dock"]
    return [item for pair in zip_longest(outgoing, incoming) for item in pair if item is not None]


def command(log, argv, env=None):
    with log.open("w") as stream:
        return subprocess.run(
            [str(word) for word in argv],
            cwd=ROOT,
            env=env,
            stdout=stream,
            stderr=subprocess.STDOUT,
            check=False,
        ).returncode


def case_result(dest, item, gpu=None, returncode=None, *, evaluation=False):
    path = dest / "run/report.json"
    if not path.is_file():
        return {**item, "status": "simulator_failed", "returncode": returncode, "gpu": gpu}
    receipt = json.loads(path.read_text())
    status = receipt["status"]
    video = path.parent / "box_transfer.mp4"
    artifact = video if evaluation else path.parent / receipt.get("demonstration", {}).get("file", "")
    if status == "placed_verified" and not artifact.is_file():
        status = "recording_failed"
    return {
        **item,
        "status": status,
        "error": receipt.get("error"),
        "gpu": gpu,
        "report": str(path),
        "video": str(video) if receipt.get("video_frames") and video.is_file() else None,
    }


def run_case(args, gpu_queue, item):
    gpu = gpu_queue.get()
    try:
        dest = args.output / item["id"]
        dest.mkdir()
        (dest / "case.json").write_text(json.dumps(item) + "\n")
        scene = dest / "model/cooperative_box_trial.usda"
        values = [str(x) for x in item["green_xy_m"]]
        yellow = [str(x) for x in item["yellow_xy_m"]]
        reverse = item["direction"] == "table-to-dock"
        setup = [
            sys.executable,
            TASK / "cooperative_scene.py",
            "--scene",
            ROOT / "real2sim/sessions/automatic_sorting_station/dual_piper_revision_03/automatic_sorting_station.usda",
            "--white-table",
            "--white-table-layout",
            "transfer-trial",
            "--seat-idle-cover",
            "--green-center-xy-m",
            *values,
            "--output",
            scene,
        ]
        if reverse:
            setup.extend(("--closed-bench", "--park-yellow-xy-m", *yellow))
        if command(dest / "scene.log", setup) != 0:
            return {**item, "status": "build_failed", "gpu": gpu}
        simulator = [
            ISAAC,
            "-u",
            TASK / "cooperative_box.py",
            "--scene",
            scene,
            "--output",
            dest / "run",
            "--gpu",
            str(gpu),
            "--transfer",
            item["direction"],
            "--speed-scale",
            "2",
        ]
        if args.grip_plan:
            simulator.extend(("--grip-plan", args.grip_plan))
        if args.lid_sweep:
            simulator.extend(("--lid-sweep", args.lid_sweep))
        if not reverse:
            simulator.extend(("--table-goal-xy-m", *yellow))
        if args.policy:
            simulator.extend(("--act-policy", args.policy, "--video"))
            if args.contact_executor:
                simulator.append("--act-contact-executor")
        else:
            simulator.append("--record-demo")
            if args.video:
                simulator.append("--video")
        env = dict(os.environ, OMNI_KIT_ACCEPT_EULA="YES")
        code = command(dest / "isaac.log", simulator, env)
        return case_result(dest, item, gpu, code, evaluation=bool(args.policy))
    finally:
        gpu_queue.put(gpu)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--grip-plan", type=Path)
    parser.add_argument("--lid-sweep", type=Path)
    parser.add_argument("--count", type=int)
    parser.add_argument("--gpus", type=int, nargs="+", default=(2, 3, 4, 5),
                        help="Device per worker. Repeat a device to run independent collection processes.")
    parser.add_argument("--policy", type=Path)
    parser.add_argument("--contact-executor", action="store_true",
                        help="Evaluate ACT proposals together with the guarded station contact skills.")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--attempt-factor", type=int, default=4,
                        help="Maximum waves of fresh geometric layouts for the collection.")
    parser.add_argument("--resume", action="store_true", help="Recover finished cases and preserve all run folders.")
    parser.add_argument("--resume-plan", type=Path,
                        help="Use a revised geometry plan while resuming preserved run results.")
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.grip_plan:
        args.grip_plan = args.grip_plan.resolve(strict=True)
    if args.lid_sweep:
        args.lid_sweep = args.lid_sweep.resolve(strict=True)
    if args.policy:
        args.policy = args.policy.resolve(strict=True)
    elif args.contact_executor:
        raise ValueError("The contact executor is available when evaluating a trained policy.")
    seed = args.seed if args.seed is not None else (9147 if args.policy else 4719)
    count = args.count or (12 if args.policy else 100)
    cases = case_list(count, seed, bool(args.policy))
    if args.attempt_factor < 1:
        raise ValueError("The campaign must allow at least one wave.")
    if args.resume_plan and not args.resume:
        raise ValueError("A revised plan requires --resume.")
    manifest = args.resume_plan or args.output / "case_manifest.json"
    expected_manifest = {"seed": seed, "cases": cases}
    if args.resume:
        saved = json.loads(manifest.read_text())
        cases = saved["cases"]
        ids = [item["id"] for item in cases]
        directions = Counter(item["direction"] for item in cases)
        if (
            saved["seed"] != seed or directions != {"dock-to-table": count // 2, "table-to-dock": count // 2}
            or len(set(ids)) != count or any(Path(name).name != name or name in {"", ".", ".."} for name in ids)
        ):
            raise ValueError("The resumed campaign requires unique case IDs, the original seed and balanced counts.")
    else:
        args.output.mkdir(parents=True)
        manifest.write_text(json.dumps(expected_manifest, indent=2) + "\n")
    if args.plan_only:
        print(f"Saved {len(cases)} geometric cases.")
        return
    queue = Queue()
    for gpu in args.gpus:
        queue.put(gpu)
    results = args.output / "cases_completed.jsonl"
    desired = Counter(item["direction"] for item in cases)
    accepted = Counter()
    ballots = []
    existing = set()

    def register(receipt, stream=None):
        direction = receipt["direction"]
        existing.add(receipt["id"])
        accepted[direction] += receipt["status"] == "placed_verified"
        ballots.append(receipt)
        if stream is not None:
            print(receipt["id"], receipt["status"], receipt.get("error") or "", flush=True)
            stream.write(json.dumps(receipt) + "\n")
            stream.flush()

    if args.resume and results.is_file():
        for line in results.read_text().splitlines():
            receipt = json.loads(line)
            if receipt["id"] not in existing:
                register(receipt)
    with ThreadPoolExecutor(max_workers=len(args.gpus)) as executor, results.open("a") as stream:
        if args.resume:
            recorded_cases = {item["id"]: item for item in cases}
            for path in args.output.glob("*/case.json"):
                item = json.loads(path.read_text())
                recorded_cases[item["id"]] = item
            for case_id, item in recorded_cases.items():
                dest = args.output / case_id
                if case_id not in existing and dest.is_dir():
                    register(case_result(dest, item, evaluation=bool(args.policy)), stream)
        for generation in range(args.attempt_factor):
            if generation:
                # Retry with new table positions and keep the original failures auditable.
                sampled = case_list(count, seed + 7919 * generation, False)
                remaining = desired - accepted
                cases = []
                for item in sampled:
                    item = {**item, "id": f"extra_{generation}_{item['id']}"}
                    direction = item["direction"]
                    if remaining[direction] > 0 and item["id"] not in existing:
                        cases.append(item)
                        remaining[direction] -= 1
            jobs = [
                executor.submit(run_case, args, queue, case)
                for case in interleave_directions(cases) if case["id"] not in existing
            ]
            for future in as_completed(jobs):
                register(future.result(), stream)
            if args.policy or not (desired - accepted):
                break
    totals = {}
    for direction in ("dock-to-table", "table-to-dock"):
        group = [item for item in ballots if item["direction"] == direction]
        totals[direction] = {
            "accepted": sum(item["status"] == "placed_verified" for item in group),
            "attempted": len(group),
        }
    report = {"test_policy": str(args.policy) if args.policy else None, "contact_executor": args.contact_executor,
              "requested": dict(desired),
              "counts": totals, "cases": ballots}
    (args.output / "campaign_report.json").write_text(json.dumps(report, indent=2) + "\n")
    return int(not args.policy and bool(desired - accepted))


if __name__ == "__main__":
    sys.exit(main())
