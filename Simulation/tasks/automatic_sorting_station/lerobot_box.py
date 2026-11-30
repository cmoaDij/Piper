"""Export complete replacement data and package an official LeRobot ACT checkpoint."""

import argparse
import json
from pathlib import Path

import numpy as np

STATE = "observation.state"
CONTEXT = "observation.environment_state"
ACTION = "action"
FPS = 20
CHUNK = 12
SKILLS = ("lid_approach", "yellow_grasp", "green_grasp")
JOINTS = [
    f"{arm}_{axis}" for arm in ("primary", "opposite")
    for axis in (*(f"joint{i}_rad" for i in range(1, 7)), "opening_m")
]
CONTEXT_NAMES = ["green_start_x_m", "green_start_y_m", "yellow_goal_x_m", "yellow_goal_y_m", *SKILLS]


def policy_context(green_xy, yellow_xy, skill):
    code = [float(name == skill) for name in SKILLS]
    if sum(code) != 1:
        raise ValueError(f"Unknown replacement skill {skill!r}.")
    return np.asarray([*green_xy, *yellow_xy, *code], dtype=np.float32)


def verified_episodes(directory, count):
    episodes = []
    for path in sorted(directory.glob("*/run/report.json")):
        report = json.loads(path.read_text())
        if report["status"] != "replacement_verified" or not report.get("demonstration"):
            continue
        if report["model"]["white_table"]["table_layout"] != "scanner-side":
            raise ValueError(f"Wrong table layout in {path}.")
        if report["outbound_leg"]["status"] != "placed_verified" or report["move_direction"] != "replacement":
            raise ValueError(f"Missing complete replacement receipt at {path}.")
        record = path.with_name(report["demonstration"]["file"])
        if not record.is_file():
            continue
        episodes.append((path.parents[1].name, report, record))
    if len(episodes) != count:
        raise ValueError(f"Expected {count} verified complete replacements, found {len(episodes)}.")
    return episodes


def make_dataset(path):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    return LeRobotDataset.create(
        repo_id=f"sorting-station/{path.name}",
        root=path,
        fps=FPS,
        robot_type="dual_piper_x",
        features={
            name: {"dtype": "float32", "shape": (len(columns),), "names": columns}
            for name, columns in ((STATE, JOINTS), (CONTEXT, CONTEXT_NAMES), (ACTION, JOINTS))
        },
        use_videos=False,
    )


def write_episode(dataset, measured, context, actions, task):
    for state, tags, command in zip(measured, context, actions, strict=True):
        dataset.add_frame({STATE: state, CONTEXT: tags, ACTION: command, "task": task})
    dataset.save_episode()


def load_episode(report, path):
    with np.load(path, allow_pickle=False) as raw:
        state = raw["state"]
        actions = raw["action"]
        phases = raw["phase"]
        time = raw["time_s"]
    if (
        report["demonstration"]["hz"] != FPS
        or not (len(state) == len(actions) == len(phases) == len(time))
        or state.shape[1] != 30
        or actions.shape[1] != len(JOINTS)
        or not np.allclose(np.diff(time), 1 / FPS, rtol=0.0, atol=1e-8)
        or not np.isfinite(state).all()
        or not np.isfinite(actions).all()
    ):
        raise ValueError(f"Invalid synchronized joint demonstration {path}.")
    return state[:, : len(JOINTS)], actions, phases, state[:, -1] > .5


def decision_windows(phases, green):
    return zip(
        SKILLS,
        (np.flatnonzero(phases == "observe"), np.flatnonzero((phases == "grip_approach") & ~green),
         np.flatnonzero(phases == "replacement_observe")),
        (np.flatnonzero(phases == "approach"), np.flatnonzero((phases == "grip_approach") & ~green),
         np.flatnonzero((phases == "grip_approach") & green)),
        strict=True,
    )


def prepare(args):
    episodes = verified_episodes(args.data, args.count)
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    val_count = max(1, len(episodes) // 10)
    validation = set(rng.choice(len(episodes), size=val_count, replace=False).tolist())
    datasets = {key: make_dataset(output / key) for key in ("act_train", "act_validation")}
    full = make_dataset(output / "full_replacements") if args.full else None
    manifest = []
    for index, (name, report, record) in enumerate(episodes):
        measured, actions, phases, green = load_episode(report, record)
        calibrated_green = report["model"]["white_table"]["green_box_center_xy_m"]
        yellow_goal = report["outbound_leg"]["placement_goal_world_center_xy_m"]
        context = {skill: policy_context(calibrated_green, yellow_goal, skill) for skill in SKILLS}
        split = "act_validation" if index in validation else "act_train"
        written = []
        for skill, source, target in decision_windows(phases, green):
            if len(source) < 3 or len(target) < CHUNK:
                raise ValueError(f"Incomplete approach evidence for {skill} in {record}.")
            # Use the observation before the approach and the final precontact joint command.
            # This gives ACT a short horizon of joint targets for each requested approach.
            sample = source[:CHUNK]
            goal = actions[target[-1]]
            dataset = datasets[split]
            written.append(int(dataset.num_episodes))
            write_episode(
                dataset, measured[sample], np.repeat(context[skill][None], len(sample), axis=0),
                np.repeat(goal[None], len(sample), axis=0), "Replace the loaded vial box with the green box",
            )
        if full is not None:
            cover = np.isin(phases, ["observe", "approach", "push_lid", "settle_lid"])
            skill_index = np.where(green, 2, np.where(cover, 0, 1))
            tags = np.stack([context[SKILLS[n]] for n in skill_index])
            write_episode(full, measured, tags, actions, "Replace the loaded vial box with the green box")
        manifest.append({"case": name, "split": split, "source": str(record.resolve()), "source_samples": len(actions),
                         "approach_episodes": written, "full_episode_index": index if full is not None else None})
        print(f"{index + 1}/{len(episodes)} {name} {len(actions)} samples", flush=True)
    for dataset in ([*datasets.values(), full] if full is not None else datasets.values()):
        dataset.finalize()
    (output / "export_manifest.json").write_text(json.dumps({
        "fps": FPS, "chunk": CHUNK, "split_seed": args.seed, "input_joint_order": JOINTS,
        "input_context_order": CONTEXT_NAMES, "source_episodes": manifest,
        "approach_target": "Final precontact expert joint command for the requested skill.",
    }, indent=2) + "\n")


def load_act(checkpoint, device):
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors

    config = PreTrainedConfig.from_pretrained(checkpoint)
    config.device = device
    policy = ACTPolicy.from_pretrained(checkpoint, config=config).to(device).eval()
    pre, post = make_pre_post_processors(
        policy.config, pretrained_path=str(checkpoint),
        preprocessor_overrides={"device_processor": {"device": device}},
    )
    return policy, pre, post


def select(args):
    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    torch.set_num_threads(2)
    torch.backends.mha.set_fastpath_enabled(False)
    checkpoints = sorted(p for p in (args.checkpoints / "checkpoints").glob("[0-9]*") if p.is_dir())
    if not checkpoints:
        raise ValueError("No official LeRobot checkpoints were found.")
    data = LeRobotDataset(
        repo_id=f"sorting-station/{args.validation.name}", root=args.validation,
        delta_timestamps={ACTION: [step / FPS for step in range(CHUNK)]},
    )
    batches = list(torch.utils.data.DataLoader(data, batch_size=64))
    scores = []
    for path in checkpoints:
        checkpoint = path / "pretrained_model"
        policy, pre, post = load_act(checkpoint, "cpu")
        absolute = torch.zeros(len(JOINTS))
        count = 0
        with torch.inference_mode():
            for batch in batches:
                sample = pre({key: batch[key] for key in (STATE, CONTEXT)})
                chunk = post(policy.predict_action_chunk(sample))
                mask = ~batch["action_is_pad"]
                absolute += ((chunk - batch[ACTION]).abs() * mask.unsqueeze(-1)).sum(dim=(0, 1))
                count += int(mask.sum())
        joint = (absolute / count).numpy()
        angular = np.delete(joint, [6, 13])
        metric = float(angular.mean() + 10.0 * joint[[6, 13]].mean())
        scores.append({"checkpoint": str(checkpoint.resolve()), "validation_metric": metric,
                       "joint_target_mae_rad": float(angular.mean()),
                       "opening_target_mae_mm": float(1000 * joint[[6, 13]].mean())})
        print(json.dumps(scores[-1]), flush=True)

    chosen = min(scores, key=lambda row: row["validation_metric"])
    policy, pre, post = load_act(Path(chosen["checkpoint"]), "cpu")

    class Bridge(torch.nn.Module):
        def __init__(self, actor):
            super().__init__()
            self.actor = actor

        def forward(self, state, context):
            sample = pre({STATE: state, CONTEXT: context})
            return post(self.actor.predict_action_chunk(sample))

    example = (batches[0][STATE][:1], batches[0][CONTEXT][:1])
    bridge = Bridge(policy).eval()
    args.output.mkdir(parents=True, exist_ok=True)
    with torch.inference_mode():
        scripted = torch.jit.trace(bridge, example, check_trace=False)
        for batch in batches:
            for index in range(min(4, len(batch[STATE]))):
                obs = (batch[STATE][index : index + 1], batch[CONTEXT][index : index + 1])
                torch.testing.assert_close(scripted(*obs), bridge(*obs), atol=2e-6, rtol=1e-5)
        scripted.save(str(args.output / "policy.ts"))
    (args.output / "validation.json").write_text(json.dumps({
        "selected": chosen, "candidates": scores, "checkpoint_selection": "validation only",
        "bridge": "LeRobot ACT action chunk with checkpoint preprocessor and postprocessor",
    }, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    dataset = sub.add_parser("prepare")
    dataset.add_argument("--data", type=Path, required=True)
    dataset.add_argument("--output", type=Path, required=True)
    dataset.add_argument("--count", type=int, default=100)
    dataset.add_argument("--seed", type=int, default=34619)
    dataset.add_argument("--full", action="store_true", help="Also export one synchronized LeRobot episode per run.")
    checkpoint = sub.add_parser("select")
    checkpoint.add_argument("--checkpoints", type=Path, required=True)
    checkpoint.add_argument("--validation", type=Path, required=True)
    checkpoint.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "prepare":
        prepare(args)
    else:
        select(args)


if __name__ == "__main__":
    main()
