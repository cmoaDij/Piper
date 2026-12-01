"""Collect or evaluate complete two-arm box replacements on the scanner-side table."""

import argparse
from collections import Counter
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import json
import os
from pathlib import Path
import sys

from box_campaign import ISAAC, TASK, command


def atomic_json(path, value):
    pending = path.with_suffix(".json.pending")
    pending.write_text(json.dumps(value, indent=2) + "\n")
    pending.replace(path)


def read_case(args, case, gpu, code):
    directory = args.output / case["id"]
    run = directory / "run"
    result = {**case, "gpu": gpu}
    report_path = run / "report.json"
    if not report_path.is_file():
        status = "interrupted" if code is None else "simulator_failed"
        return {**result, "status": status, "returncode": code, "log": str(directory / "sim.log")}
    report = json.loads(report_path.read_text())
    result.update(status=report["status"], report=str(report_path), error=report.get("error"))
    if report["status"] == "replacement_verified":
        if args.policy:
            if len(report["policy"]["accepted_proposals"]) != 5:
                raise RuntimeError(f"A successful policy receipt is missing a requested ACT approach at {report_path}.")
        else:
            recording = run / report["demonstration"]["file"]
            if not recording.is_file():
                return {**result, "status": "recording_failed"}
            result["recording"] = str(recording)
    video = run / "box_transfer.mp4"
    if case.get("video") and report["video_frames"] and video.is_file():
        result["video"] = str(video)
    return result


def run_case(args, case, gpu, cpus):
    directory = args.output / case["id"]
    directory.mkdir()
    atomic_json(directory / "case.json", case)
    scene = directory / "model/cooperative_box_trial.usda"
    run = directory / "run"
    setup = [
        sys.executable, TASK / "cooperative_scene.py", "--scene", args.source_scene, "--white-table", "--seat-idle-cover",
        "--green-center-xy-m", *case["green_xy_m"], "--output", scene,
    ]
    result = {**case, "gpu": gpu}
    if command(directory / "scene.log", setup):
        return {**result, "status": "build_failed", "log": str(directory / "scene.log")}
    simulator = [
        ISAAC, "-u", TASK / "cooperative_box.py", "--scene", scene, "--transfer", "replacement",
        "--grip-plan", args.outbound_grips, "--carry-route", args.outbound_route,
        "--return-grip-plan", args.return_grips, "--return-carry-route", args.return_route,
        "--table-goal-xy-m", *case["yellow_xy_m"], "--analytical-ik", "--output", run, "--gpu", gpu,
        "--cpu-threads", args.cpu_threads,
    ]
    if args.policy:
        simulator.extend(("--lerobot-policy", args.policy))
    else:
        simulator.append("--record-demo")
    if case.get("video"):
        simulator.append("--video")
    if cpus:
        simulator[:0] = ["taskset", "--cpu-list", ",".join(map(str, cpus))]
    env = os.environ.copy()
    env.update(OMNI_KIT_ACCEPT_EULA="YES", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
               PYTHONPATH=str(args.eaik))
    code = command(directory / "sim.log", simulator, env=env)
    return read_case(args, case, gpu, code)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--source-scene", type=Path, required=True)
    parser.add_argument("--outbound-grips", type=Path, required=True)
    parser.add_argument("--outbound-route", type=Path, required=True)
    parser.add_argument("--return-grips", type=Path, required=True)
    parser.add_argument("--return-route", type=Path, required=True)
    parser.add_argument("--eaik", type=Path, required=True)
    parser.add_argument("--gpu", type=int, nargs="+", required=True)
    parser.add_argument("--cpu-threads", type=int, default=4)
    parser.add_argument("--cpus-per-worker", type=int, default=0)
    parser.add_argument("--count", type=int, default=100, help="Required successful complete expert episodes.")
    parser.add_argument("--policy", type=Path, help="Evaluate the official LeRobot bridge on every listed case.")
    parser.add_argument("--resume", action="store_true", help="Continue a stopped campaign using its saved manifest.")
    args = parser.parse_args()
    if args.cpu_threads < 1 or args.count < 1 or args.cpus_per_worker < 0:
        parser.error("Thread and collection counts must be positive. CPU affinity may be zero.")
    for name in ("cases", "source_scene", "outbound_grips", "outbound_route", "return_grips", "return_route", "eaik"):
        setattr(args, name, getattr(args, name).resolve(strict=True))
    if args.policy:
        args.policy = args.policy.resolve(strict=True)
    args.output = args.output.resolve()
    plan = json.loads(args.cases.read_text())
    cases = plan["cases"]
    if len({c["id"] for c in cases}) != len(cases) or len(cases) < (1 if args.policy else args.count):
        raise ValueError("The manifest needs a distinct case for every requested episode.")
    uses = {"cases": plan, "mode": "act_holdout" if args.policy else "expert", "requested_recordings": args.count,
            "policy": str(args.policy) if args.policy else None,
            "source_scene": str(args.source_scene), "outbound_grips": str(args.outbound_grips),
            "outbound_route": str(args.outbound_route), "return_grips": str(args.return_grips),
            "return_route": str(args.return_route)}
    manifest_path = args.output / "manifest.json"
    summary_path = args.output / "summary.json"
    if args.resume:
        if json.loads(manifest_path.read_text()) != uses:
            raise ValueError("The resume arguments differ from the saved campaign manifest.")
        results = json.loads(summary_path.read_text())["results"] if summary_path.is_file() else []
        received = {row["id"] for row in results}
        results.extend(read_case(args, case, None, None) for case in cases
                       if (args.output / case["id"]).is_dir() and case["id"] not in received)
    else:
        args.output.mkdir(parents=True)
        atomic_json(manifest_path, uses)
        results = []
    target = len(cases) if args.policy else args.count
    verified = sum(r["status"] == "replacement_verified" for r in results)
    attempted = {row["id"] for row in results}
    cases = [case for case in cases if case["id"] not in attempted]
    next_case = 0
    all_cpus = sorted(os.sched_getaffinity(0))
    width = args.cpus_per_worker
    if width * len(args.gpu) > len(all_cpus):
        parser.error("The requested CPU affinity groups exceed the available CPUs.")
    available = [(gpu, all_cpus[worker * width : (worker + 1) * width]) for worker, gpu in enumerate(args.gpu)]
    futures = {}

    def save_summary():
        atomic_json(summary_path, {
            "mode": uses["mode"], "target": target, "attempted": len(results), "verified": verified,
            "counts": dict(Counter(row["status"] for row in results)), "results": results,
        })

    save_summary()
    with ThreadPoolExecutor(max_workers=len(available)) as pool:
        while available or futures:
            # Limit the number of live expert cases to the number of recordings still needed.
            done = len(results) if args.policy else verified
            while available and next_case < len(cases) and done + len(futures) < target:
                gpu, cpus = available.pop(0)
                case = cases[next_case]
                next_case += 1
                futures[pool.submit(run_case, args, case, gpu, cpus)] = (case, gpu, cpus)
            if not futures:
                break
            completed, _ = wait(futures, return_when=FIRST_COMPLETED)
            for future in completed:
                case, gpu, cpus = futures.pop(future)
                available.append((gpu, cpus))
                try:
                    result = future.result()
                except Exception as error:
                    result = {**case, "gpu": gpu, "status": "worker_failed", "error": str(error)}
                results.append(result)
                verified += result["status"] == "replacement_verified"
                save_summary()
                print(f"{len(results)} attempts, {verified} verified, {case['id']}: "
                      f"{result['status']} {result.get('error') or ''}", flush=True)
    if args.policy and len(results) != target:
        return 1
    return 0 if args.policy or verified == target else 1


if __name__ == "__main__":
    raise SystemExit(main())
