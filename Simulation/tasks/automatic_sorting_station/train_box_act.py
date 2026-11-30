"""Train a small conditional VAE and action-chunk transformer on verified box episodes."""

import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
import torch
from torch import nn

PROPRIO_DIM = 14
CHUNK = 20


class ActionChunkTransformer(nn.Module):
    def __init__(self, state_dim, chunk=CHUNK, width=128, latent=16):
        super().__init__()
        self.latent = latent
        self.state_q = nn.Linear(PROPRIO_DIM, width)
        self.state_scene = nn.Linear(state_dim - PROPRIO_DIM, width)
        self.style_action = nn.Linear(PROPRIO_DIM, width)
        self.summary_token = nn.Parameter(torch.zeros(1, 1, width))
        self.posterior_positions = nn.Parameter(torch.zeros(1, chunk + 2, width))
        self.posterior = nn.TransformerEncoder(
            nn.TransformerEncoderLayer(width, 4, 4 * width, batch_first=True),
            num_layers=2,
            enable_nested_tensor=False,
        )
        self.style_distribution = nn.Linear(width, 2 * latent)
        self.style = nn.Linear(latent, width)
        self.observation_positions = nn.Parameter(torch.zeros(1, 3, width))
        self.scene_encoder = nn.TransformerEncoder(
            nn.TransformerEncoderLayer(width, 4, 4 * width, batch_first=True),
            num_layers=2,
            enable_nested_tensor=False,
        )
        self.queries = nn.Parameter(torch.randn(1, chunk, width) / width**0.5)
        self.decoder = nn.TransformerDecoder(
            nn.TransformerDecoderLayer(width, 4, 4 * width, batch_first=True), num_layers=2
        )
        self.action = nn.Linear(width, PROPRIO_DIM)

    def decode(self, state, latent):
        q_token = self.state_q(state[:, :PROPRIO_DIM])
        scene_token = self.state_scene(state[:, PROPRIO_DIM:])
        tokens = torch.stack((q_token, scene_token, self.style(latent)), dim=1)
        memory = self.scene_encoder(tokens + self.observation_positions)
        return self.action(self.decoder(self.queries.expand(state.shape[0], -1, -1), memory))

    def forward(self, state, actions, padding):
        q_token = self.state_q(state[:, :PROPRIO_DIM]).unsqueeze(1)
        sequence = torch.cat(
            (
                self.summary_token.expand(state.shape[0], -1, -1),
                q_token,
                self.style_action(actions),
            ),
            dim=1,
        )
        extra = torch.zeros((state.shape[0], 2), dtype=torch.bool, device=state.device)
        masked = torch.cat((extra, padding), dim=1)
        encoded = self.posterior(sequence + self.posterior_positions, src_key_padding_mask=masked)
        mean, logvar = self.style_distribution(encoded[:, 0]).chunk(2, dim=-1)
        logvar = logvar.clamp(-9.0, 7.0)
        latent = mean + torch.exp(0.5 * logvar) * torch.randn_like(mean)
        return self.decode(state, latent), mean, logvar


class Inference(nn.Module):
    def __init__(self, model, state_mean, state_scale, action_mean, action_scale, cover_to_grip_s,
                 grip_ready_s, approach_proposals):
        super().__init__()
        self.model = model
        self.register_buffer("state_mean", torch.as_tensor(state_mean))
        self.register_buffer("state_scale", torch.as_tensor(state_scale))
        self.register_buffer("action_mean", torch.as_tensor(action_mean))
        self.register_buffer("action_scale", torch.as_tensor(action_scale))
        self.register_buffer("cover_to_grip_s", torch.tensor(cover_to_grip_s, dtype=torch.float32))
        self.register_buffer("grip_ready_s", torch.tensor(grip_ready_s, dtype=torch.float32))
        self.register_buffer("approach_proposals", torch.tensor(approach_proposals, dtype=torch.bool))

    def forward(self, raw_state):
        state = (raw_state - self.state_mean) / self.state_scale
        latent = torch.zeros((state.shape[0], self.model.latent), dtype=state.dtype, device=state.device)
        chunk = self.model.decode(state, latent)
        return chunk * self.action_scale + self.action_mean


def verified_episodes(root):
    episodes = []
    for report_path in sorted(root.rglob("report.json")):
        report = json.loads(report_path.read_text())
        if report.get("status") != "placed_verified" or "demonstration" not in report:
            continue
        path = report_path.parent / report["demonstration"]["file"]
        with np.load(path, allow_pickle=False) as data:
            states, actions, stamp = data["state"], data["action"], data["time_s"]
        if len(states) < 2 * CHUNK or len(states) != len(actions) or len(states) != len(stamp):
            raise ValueError(f"Invalid ACT episode length at {path}.")
        if states.shape[1] != 30 or actions.shape[1] != PROPRIO_DIM:
            raise ValueError(f"ACT state/action schema mismatch at {path}.")
        if (
            not np.isfinite(states).all()
            or not np.isfinite(actions).all()
            or not np.allclose(np.diff(stamp), 0.05)
        ):
            raise ValueError(f"Non-finite or unsynchronized ACT episode at {path}.")
        episodes.append((path, report["move_direction"], np.column_stack((states, stamp.astype(np.float32))), actions))
    return episodes


def approach_segments(episodes):
    """Pair the observed scene before each approach with its expert joint goals."""
    segments = []
    for path, direction, state, action in episodes:
        with np.load(path, allow_pickle=False) as data:
            phase = data["phase"]
        observe = np.flatnonzero(phase == "observe")
        grips = np.flatnonzero(phase == "grip_approach")
        decisions = [(observe, grips[-1])]
        if direction == "dock-to-table":
            cover = np.flatnonzero(phase == "approach")
            decisions = [(observe, cover[-1]), (grips[:14], grips[-1])]
        for indices, goal in decisions:
            if not len(indices):
                raise ValueError(f"Approach observations are missing in {path}.")
            segment = state[indices]
            targets = np.repeat(action[goal][None], len(segment), axis=0)
            segments.append((path, direction, segment, targets))
    return segments


def batch(episodes, batch_size, rng, stats, device, *, perturb=False):
    mean, scale, action_mean, action_scale = stats
    states, actions, pads = [], [], []
    for choice in rng.integers(0, len(episodes), batch_size):
        _, _, s, a = episodes[choice]
        t = rng.integers(0, len(s))
        times = np.arange(t, t + CHUNK)
        measured = s[t].copy()
        if perturb:
            # The same expert targets should recover small tracking errors in the measured joints.
            measured[:PROPRIO_DIM] += rng.normal(
                scale=np.tile([0.015] * 6 + [0.0004], 2), size=PROPRIO_DIM
            )
        states.append((measured - mean) / scale)
        actions.append((a[np.minimum(times, len(a) - 1)] - action_mean) / action_scale)
        pads.append(times >= len(a))
    return tuple(torch.from_numpy(np.asarray(xs)).to(device) for xs in (states, actions, pads))


def score(predicted, desired, padding):
    return ((predicted - desired).abs() * (~padding)[..., None]).sum() / (
        (~padding).sum().clamp(min=1) * PROPRIO_DIM
    )


def train(args):
    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    episodes = verified_episodes(args.data)
    counts = Counter(item[1] for item in episodes)
    if (
        len(episodes) < args.min_episodes
        or min(counts.get(name, 0) for name in ("dock-to-table", "table-to-dock")) < 2
    ):
        raise ValueError(
            f"Need at least {args.min_episodes} verified two-direction episodes. Found {dict(counts)}."
        )
    train_set, val_set = [], []
    for direction in sorted(counts):
        subset = [item for item in episodes if item[1] == direction]
        order = rng.permutation(len(subset))
        count = max(1, len(subset) // 10)
        val_set.extend(subset[k] for k in order[:count])
        train_set.extend(subset[k] for k in order[count:])
    train_batches = approach_segments(train_set) if args.approach_proposals else train_set
    val_batches = approach_segments(val_set) if args.approach_proposals else val_set
    all_states = np.concatenate([item[2] for item in train_batches])
    commands = np.concatenate([item[3] for item in train_batches])
    cover_times = []
    ready_times = {"dock-to-table": [], "table-to-dock": []}
    for path, direction, _, _ in train_set:
        receipt = json.loads((path.parent / "report.json").read_text())
        ready_times[direction].extend(
            phase["simulation_s"] for phase in receipt["phases"] if phase["phase"] == "squeeze"
        )
        if direction == "dock-to-table":
            cover_times.extend(
                phase["simulation_s"] for phase in receipt["phases"] if phase["phase"] == "grip_approach"
            )
    cover_to_grip_s = float(np.median(cover_times)) if cover_times else 0.0
    grip_ready_s = [float(np.median(ready_times[name])) for name in ("dock-to-table", "table-to-dock")]
    stats = (
        all_states.mean(axis=0),
        np.maximum(all_states.std(axis=0), 0.0005),
        commands.mean(axis=0),
        np.maximum(commands.std(axis=0), np.tile([0.012] * 6 + [0.0015], 2)),
    )
    stats = tuple(np.asarray(item, dtype=np.float32) for item in stats)
    device = torch.device(args.device)
    model = ActionChunkTransformer(all_states.shape[1]).to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr)
    args.output.mkdir(parents=True)
    progress = []
    best_loss = float("inf")
    checkpoint = args.output / "checkpoint.pt"
    for tick in range(1, args.steps + 1):
        model.train()
        state, action, pad = batch(train_batches, args.batch, rng, stats, device, perturb=True)
        prediction, mean, logvar = model(state, action, pad)
        l1 = score(prediction, action, pad)
        kl = -0.5 * (1 + logvar - mean.square() - logvar.exp()).sum(dim=-1).mean()
        loss = l1 + min(0.04, 0.04 * tick / 500.0) * kl
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 5.0)
        optimizer.step()
        if tick % args.log_interval == 0 or tick in (1, args.steps):
            model.eval()
            with torch.inference_mode():
                validation = []
                for _ in range(8):
                    obs, target, mask = batch(val_batches, args.batch, rng, stats, device)
                    out = model.decode(obs, torch.zeros((len(obs), model.latent), device=device))
                    validation.append(float(score(out, target, mask)))
            record = {
                "step": tick,
                "train_l1": float(l1.detach()),
                "train_kl": float(kl.detach()),
                "validation_l1": float(np.mean(validation)),
            }
            progress.append(record)
            print(json.dumps(record), flush=True)
            if record["validation_l1"] < best_loss:
                best_loss = record["validation_l1"]
                torch.save(model.state_dict(), checkpoint)
    model.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
    wrapper = Inference(model.cpu().eval(), *stats, cover_to_grip_s, grip_ready_s, args.approach_proposals).eval()
    torch.backends.mha.set_fastpath_enabled(False)
    example = torch.as_tensor(all_states[:1])
    with torch.inference_mode():
        compiled = torch.jit.trace(wrapper, (example,), check_trace=True)
        compiled.save(str(args.output / "policy.ts"))
    report = {
        "method": "goal-conditioned state ACT with a conditional VAE",
        "reference": "https://arxiv.org/abs/2304.13705",
        "demonstrations": dict(counts),
        "hz": 20,
        "chunk": CHUNK,
        "action_representation": (
            "14 absolute targets for the next physically guarded approach"
            if args.approach_proposals else "14 absolute joint position and gripper targets"
        ),
        "approach_proposals": args.approach_proposals,
        "conditions_on_elapsed_simulation_time": True,
        "demonstrated_cover_to_grip_time_s": cover_to_grip_s,
        "demonstrated_grip_ready_time_s": dict(zip(("dock-to-table", "table-to-dock"), grip_ready_s)),
        "seed": args.seed,
        "parameters": sum(p.numel() for p in model.parameters()),
        "best_validation_l1": best_loss,
        "train": [str(item[0]) for item in train_set],
        "validation": [str(item[0]) for item in val_set],
        "history": progress,
    }
    (args.output / "training_report.json").write_text(json.dumps(report, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=4719)
    parser.add_argument("--min-episodes", type=int, default=100)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--steps", type=int, default=6000)
    parser.add_argument("--approach-proposals", action="store_true",
                        help="Learn approach goals at the verified observation and contact boundaries.")
    parser.add_argument("--batch", type=int, default=128)
    parser.add_argument("--lr", type=float, default=0.0003)
    parser.add_argument("--log-interval", type=int, default=200)
    train(parser.parse_args())


if __name__ == "__main__":
    main()
