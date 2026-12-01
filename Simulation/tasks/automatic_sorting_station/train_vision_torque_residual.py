"""Train a conservative offline DQN from recorded station recovery transitions."""

import argparse
import json
from collections import Counter
from hashlib import file_digest
from itertools import pairwise
from pathlib import Path
from time import perf_counter_ns

import numpy as np
from vision_torque_residual import (
    ACTION_MM,
    INPUTS,
    MAX_AGE_S,
    VisionTorquePolicy,
    intervention_allowed,
)


def receipt(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def episode(path):
    samples = path / "vision_torque" / "samples.jsonl"
    rows = [json.loads(line) for line in samples.read_text().splitlines()]
    result = json.loads((path / "report.json").read_text())
    last_skill = result.get("skill_controller", {}).get("last_result") or {}
    error = last_skill.get("details", {}).get("reason", result.get("error")) or ""
    slip_stop = "slip" in error.lower()
    transitions = []
    for index, (left, right) in enumerate(pairwise(rows)):
        dt = right["t_s"] - left["t_s"]
        if (not left["active"] or not right["active"] or left["box"] != right["box"]
                or not .018 <= dt <= MAX_AGE_S):
            continue
        start = np.asarray(left["state"], dtype=np.float32)
        end = np.asarray(right["state"], dtype=np.float32)
        a = left["true_down_mm_reward_only"]
        b = right["true_down_mm_reward_only"]
        if start.shape != (len(INPUTS),) or end.shape != start.shape or a is None or b is None:
            continue
        action = ACTION_MM.index(left["requested_mm"])
        # A shorter controller interval carries proportionately less squeeze cost.
        down = max(0., b)
        progression = max(0., b - a)
        effort = left["applied_mm"] / ACTION_MM[-1]
        reward = -.20 * (down / 2.)**2 * dt / .1 - .8 * progression - .16 * effort**2 * dt / .1
        done = (not result.get("truncated", False) if index == len(rows) - 2
                else not rows[index + 2]["active"])
        if done and slip_stop and down > .6:
            reward -= 3.
        transitions.append((start, action, np.clip(reward, -8., 0.), end, 0. if done else .94 ** (dt / .1)))
    positives = sum(intervention_allowed(row[0]) for row in transitions)
    return transitions, {
        "run": str(path.resolve()), "sha256": receipt(samples), "samples": len(rows),
        "transitions": len(transitions), "possible_interventions": positives,
        "actions": dict(Counter(row[1] for row in transitions)),
        "terminal_slip_guard": slip_stop,
    }


def tensors(rows, mean, scale):
    import torch

    state, actions, rewards, next_state, discount = zip(*rows)
    normalize = lambda value: np.clip((np.stack(value) - mean) / scale, -6., 6.)
    return (
        torch.from_numpy(normalize(state)), torch.tensor(actions), torch.tensor(rewards, dtype=torch.float32),
        torch.from_numpy(normalize(next_state)), torch.tensor(discount, dtype=torch.float32),
        torch.tensor([intervention_allowed(row) for row in next_state]),
    )


def benchmark(policy, states):
    eligible = [s for s in states if intervention_allowed(s)]
    timings = []
    for i in range(5000):
        state = states[i % len(states)] if not eligible else eligible[i % len(eligible)]
        start = perf_counter_ns()
        policy.action_mm(state)
        timings.append((perf_counter_ns() - start) / 1000.)
    return dict(zip(("p50", "p95", "p99"), np.percentile(timings, [50, 95, 99]).tolist(), strict=True))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--train", type=Path, nargs="+", required=True)
    cli.add_argument("--validation", type=Path, nargs="+", default=[])
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--seed", type=int, default=2784)
    cli.add_argument("--updates", type=int, default=2400)
    args = cli.parse_args()
    if args.updates < 1:
        cli.error("--updates must be positive")

    import torch
    from torch import nn
    from torch.nn import functional as F

    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    training, training_receipts = zip(*(episode(path) for path in args.train))
    validation = [episode(path) for path in args.validation]
    validation_receipts = [item[1] for item in validation]
    run_digests = [run["sha256"] for run in (*training_receipts, *validation_receipts)]
    if len(run_digests) != len(set(run_digests)):
        raise ValueError("Each training and validation episode must come from a separate collected run.")
    data = [row for run in training for row in run]
    held = [row for run, _ in validation for row in run]
    if len(data) < 30 or len({row[1] for row in data}) < 2:
        raise ValueError("Training requires measured transitions with multiple observed actions.")
    if args.validation and not held:
        raise ValueError("The validation episodes contain no usable transitions.")
    states = np.stack([row[0] for row in data])
    mean = states.mean(axis=0)
    scale = np.maximum(states.std(axis=0), np.asarray([.20, .40, .35] * 3 + [.003] * 12 + [.02],
                                                      dtype=np.float32))
    values = tensors(data, mean, scale)
    net = nn.Sequential(nn.Linear(len(INPUTS), 16), nn.ReLU(), nn.Linear(16, 16), nn.ReLU(),
                        nn.Linear(16, len(ACTION_MM)))
    target = nn.Sequential(nn.Linear(len(INPUTS), 16), nn.ReLU(), nn.Linear(16, 16), nn.ReLU(),
                           nn.Linear(16, len(ACTION_MM)))
    target.load_state_dict(net.state_dict())
    optimizer = torch.optim.AdamW(net.parameters(), lr=.001, weight_decay=.002)
    loss_trace = []
    for step in range(args.updates):
        indices = torch.randint(len(data), (64,))
        state, action, reward, next_state, discount, eligible = (value[indices] for value in values)
        q_values = net(state)
        demonstrated = q_values.gather(1, action[:, None])[:, 0]
        with torch.no_grad():
            choose = net(next_state).argmax(dim=1)
            choose = torch.where(eligible, choose, 0)
            y = reward + discount * target(next_state).gather(1, choose[:, None])[:, 0]
        conservative = (torch.logsumexp(q_values, dim=1) - demonstrated).mean()
        loss = F.smooth_l1_loss(demonstrated, y) + .20 * conservative
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 2.)
        optimizer.step()
        if step % 80 == 79:
            target.load_state_dict(net.state_dict())
        if step % 300 == 299 or step == args.updates - 1:
            loss_trace.append({"update": step + 1, "loss": float(loss.detach())})
    net.eval()
    args.output.mkdir(parents=True, exist_ok=False)
    checkpoint = args.output / "policy.json"
    model = {
        "schema": 1, "inputs": INPUTS, "actions_mm": ACTION_MM, "mean": mean.tolist(), "scale": scale.tolist(),
        "layers": [{"weights": layer.weight.detach().T.tolist(), "bias": layer.bias.detach().tolist()}
                   for layer in net if isinstance(layer, nn.Linear)],
    }
    checkpoint.write_text(json.dumps(model, separators=(",", ":")) + "\n")
    policy = VisionTorquePolicy.load(checkpoint)
    validation_error = None
    selected = []
    if held:
        state, action, reward, next_state, discount, eligible = tensors(held, mean, scale)
        with torch.no_grad():
            next_q = net(next_state)
            next_value = torch.where(eligible, next_q.max(dim=1).values, next_q[:, 0])
            validation_error = (net(state).gather(1, action[:, None])[:, 0] - reward
                                - discount * next_value).abs().mean().item()
        selected = [policy.action_mm(row[0]) for row in held]
    summary = {
        "algorithm": "offline double DQN with conservative Q regularization",
        "seed": args.seed, "updates": args.updates, "parameters": sum(p.numel() for p in net.parameters()),
        "training": training_receipts, "validation": validation_receipts, "loss_trace": loss_trace,
        "held_episode_bellman_mae": validation_error,
        "held_episode_action_counts_mm": dict(Counter(selected)),
        "cpu_guard_and_inference_us": benchmark(policy, [row[0] for row in (held or data)]),
        "checkpoint_sha256": receipt(checkpoint),
    }
    (args.output / "training.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
