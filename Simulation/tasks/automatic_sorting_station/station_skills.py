"""Local observations, skill permissions and acceptance for the sorting station."""

from dataclasses import asdict, dataclass, field
from enum import Enum
from math import isfinite
from time import monotonic
from typing import Protocol


class StationError(RuntimeError):
    pass


class Phase(str, Enum):
    PICK = "pick_vial"
    PLACE = "place_vial"
    CLOSE = "close_lid"
    REMOVE = "remove_old_box"
    INSTALL = "install_new_box"
    OPEN = "open_lid"
    DONE = "done"
    PAUSED = "paused"


@dataclass(frozen=True)
class Job:
    source_slot: str
    target_slot: str
    instruction: str
    old_box: str = "YellowBox"
    new_box: str = "GreenBox"
    table: str = "WhiteTable"
    dock: str = "Dock_B"
    transfer_only: bool = False
    new_box_load: frozenset[str] = frozenset()


@dataclass(frozen=True)
class Slot:
    state: str = "unknown"
    center_m: tuple[float, float, float] | None = None
    top_error_m: float | None = None
    xy_error_m: float | None = None
    top_stable: bool = False


@dataclass(frozen=True)
class Box:
    location: str | None = None
    position_m: tuple[float, float, float] | None = None
    lid_deg: float | None = None
    stable: bool = False
    lid_stable: bool = False
    occupied_slots: tuple[str, ...] | None = None


@dataclass(frozen=True)
class Observation:
    observation_id: str
    captured_at: float
    frames_jpeg: tuple[bytes, ...]
    slots: dict[str, Slot] = field(default_factory=dict)
    boxes: dict[str, Box] = field(default_factory=dict)
    held: bool | None = None
    dock_empty: bool | None = None
    retry_alignment_clear: bool | None = None
    rack_pose_world: tuple[tuple[float, ...], ...] | None = None

    def public(self):
        return {
            "observation_id": self.observation_id,
            "slots": {name: asdict(slot) for name, slot in self.slots.items()},
            "boxes": {name: asdict(box) for name, box in self.boxes.items()},
            "held": self.held,
            "dock_empty": self.dock_empty,
            "retry_alignment_clear": self.retry_alignment_clear,
            "rack_pose_world": self.rack_pose_world,
        }


@dataclass(frozen=True)
class ToolCall:
    name: str
    arguments: dict[str, str]


@dataclass(frozen=True)
class Result:
    status: str
    skill: str
    details: dict = field(default_factory=dict)


@dataclass(frozen=True)
class LiftCheck:
    lifted_m: float
    grip_stable: bool


@dataclass(frozen=True)
class CarryCheck:
    lifted_m: float
    slip_m: float
    grip_stable: bool
    stable_at_goal_before_release: bool


class Obstructed(StationError):
    """The descent stopped and the gripper retreated with the vial still held."""

    def __init__(self, evidence):
        super().__init__("Insertion obstructed. Descent stopped and vial retracted while held.")
        self.evidence = evidence


class Station(Protocol):
    def observe(self, phase: Phase, *, retry_alignment: bool = False) -> Observation: ...
    def pick_vial(self, source_slot: str) -> LiftCheck: ...
    def place_vial(self, target_slot: str) -> None: ...
    def close_lid(self, box: str) -> None: ...
    def move_box_bimanual(self, box: str, destination: str) -> CarryCheck: ...
    def open_lid(self, box: str) -> None: ...


class Selector(Protocol):
    def select(self, instruction: str, observation: Observation, tools: list[dict]) -> ToolCall: ...
    def result(self, result: Result) -> None: ...


@dataclass(frozen=True)
class Acceptance:
    vial_lift_m: float
    vial_xy_error_m: float
    vial_height_error_m: float
    box_lift_m: float
    box_slip_m: float
    lid_closed_deg: float
    lid_open_deg: float

    def __post_init__(self):
        if any(not isfinite(value) or value <= 0 for value in asdict(self).values()):
            raise ValueError("Acceptance thresholds must be finite and positive.")
        if self.lid_open_deg <= self.lid_closed_deg:
            raise ValueError("The open and closed lid angles must be distinguishable.")


TOOL_DESCRIPTIONS = {
    "pick_vial": "Align the D435 to the requested source vial, grasp, and verify a short vertical lift.",
    "place_vial": "Align the held vial to the requested empty slot and perform a guarded vertical placement.",
    "close_lid": "Close the old box along its hinge and verify its lid is seated.",
    "move_box_bimanual": "Grip both sides, verify a trial lift, and move the box to the selected support.",
    "open_lid": "Open the seated replacement box along its hinge and verify its contents.",
    "reobserve": "Acquire a fresh D435 keyframe and check the local state again.",
    "pause": "Hold the current safe state and await an operator.",
}


def schema(name, observation, arguments):
    values = {**arguments, "observation_id": observation.observation_id}
    return {
        "type": "function",
        "name": name,
        "description": TOOL_DESCRIPTIONS[name],
        "strict": True,
        "parameters": {
            "type": "object",
            "properties": {key: {"type": "string", "enum": [value]} for key, value in values.items()},
            "required": list(values),
            "additionalProperties": False,
        },
    }


def check_call(call, offered):
    tool = next((tool for tool in offered if tool["name"] == call.name), None)
    if tool is None:
        raise StationError(f"Unlisted skill {call.name!r}.")
    properties = tool["parameters"]["properties"]
    if call.arguments != {key: value["enum"][0] for key, value in properties.items()}:
        raise StationError(f"Invalid parameters for {call.name!r} in this observation.")


class StationController:
    def __init__(self, station, job, acceptance, *, observation_max_age_s=20.0, clock=monotonic, event=None):
        if not isfinite(observation_max_age_s) or observation_max_age_s <= 0:
            raise ValueError("Observation expiry must be finite and positive.")
        self.station = station
        self.job = job
        self.acceptance = acceptance
        self.clock = clock
        self.max_age = observation_max_age_s
        self.event = event or (lambda event, data: None)
        self.phase = Phase.PICK
        self.obstruction = False
        self.recovery_observation_required = False
        self.previous_observation_ids = set()
        self.current_observation = None
        self.placement = None

    @staticmethod
    def slot(observation, name):
        return observation.slots.get(name, Slot())

    @staticmethod
    def box(observation, name):
        return observation.boxes.get(name, Box())

    def action(self, observation):
        job = self.job
        source = self.slot(observation, job.source_slot)
        target = self.slot(observation, job.target_slot)
        old = self.box(observation, job.old_box)
        new = self.box(observation, job.new_box)
        if self.phase is Phase.PICK and observation.held is False and source.state == "occupied" and target.state == "empty":
            return "pick_vial", {"source_slot": job.source_slot}
        if self.phase is Phase.PLACE and observation.held is True and target.state == "empty":
            if not self.recovery_observation_required and (not self.obstruction or observation.retry_alignment_clear is True):
                return "place_vial", {"target_slot": job.target_slot}
        if self.phase is Phase.CLOSE and observation.held is False and self.seated(observation):
            if self.box_at(old, job.dock) and self.lid_is_open(old):
                return "close_lid", {"box": job.old_box}
        if self.phase is Phase.REMOVE and observation.held is False and self.placement is not None:
            if self.box_at(old, job.dock) and self.lid_is_closed(old) and self.box_at(new, job.table):
                return "move_box_bimanual", {"box": job.old_box, "destination": job.table}
        if self.phase is Phase.INSTALL and observation.held is False and observation.dock_empty is True:
            if self.box_at(old, job.table) and self.box_at(new, job.table) and self.lid_is_closed(new):
                return "move_box_bimanual", {"box": job.new_box, "destination": job.dock}
        if self.phase is Phase.OPEN and observation.held is False:
            if self.box_at(new, job.dock) and self.lid_is_closed(new) and job.new_box_load:
                return "open_lid", {"box": job.new_box}
        return None

    def offered(self, observation):
        if self.phase in {Phase.DONE, Phase.PAUSED}:
            return []
        action = self.action(observation)
        if action is not None:
            name, arguments = action
            return [schema(name, observation, arguments)]
        return [schema(name, observation, {}) for name in ("reobserve", "pause")]

    def fresh(self, observation):
        age = self.clock() - observation.captured_at
        return isfinite(age) and 0 <= age < self.max_age

    def observe(self, *, assess_retry=False):
        self.current_observation = None
        for _ in range(3):
            observation = self.station.observe(self.phase, retry_alignment=assess_retry)
            if (not observation.observation_id or observation.observation_id in self.previous_observation_ids
                    or not observation.frames_jpeg):
                raise StationError("Expected a unique, fresh observation with a D435 keyframe.")
            self.previous_observation_ids.add(observation.observation_id)
            if self.fresh(observation):
                self.current_observation = observation
                self.event("observation", observation.public())
                return observation
            self.event("observation_expired", {"observation_id": observation.observation_id})
        raise StationError("The D435 observations expired during acquisition.")

    def seated(self, observation):
        target = self.slot(observation, self.job.target_slot)
        return (target.state == "occupied" and target.top_stable
                and target.top_error_m is not None and abs(target.top_error_m) <= self.acceptance.vial_height_error_m
                and target.xy_error_m is not None and 0 <= target.xy_error_m <= self.acceptance.vial_xy_error_m)

    @staticmethod
    def box_at(box, location):
        return (box.location == location and box.stable and box.position_m is not None
                and len(box.position_m) == 3 and all(isfinite(value) for value in box.position_m))

    def lid_is_closed(self, box):
        return box.lid_stable and box.lid_deg is not None and abs(box.lid_deg) <= self.acceptance.lid_closed_deg

    def lid_is_open(self, box):
        return box.lid_stable and box.lid_deg is not None and box.lid_deg >= self.acceptance.lid_open_deg

    def run(self, selector: Selector, *, max_rounds=16, until_phase=None):
        continuation = None
        for _ in range(max_rounds):
            observation = continuation
            if observation is None or not self.fresh(observation):
                observation = self.observe(assess_retry=self.obstruction and not self.recovery_observation_required)
            offered = self.offered(observation)
            call = selector.select(self.job.instruction, observation, offered)
            check_call(call, offered)
            self.event("call", {**asdict(call), "offered": [tool["name"] for tool in offered]})
            result = self.execute(call, observation)
            continuation = self.current_observation if result.status in {"observed", "precondition_changed"} else None
            selector.result(result)
            self.event("result", asdict(result))
            if self.phase in {Phase.DONE, Phase.PAUSED} or self.phase is until_phase:
                return self.phase
        self.phase = Phase.PAUSED
        self.event("result", asdict(Result("paused", "pause", {"reason": "decision limit"})))
        return self.phase

    def execute(self, call, observation):
        # Keep the checks here as well so direct callers cannot bypass the local authority.
        if self.current_observation is not observation:
            raise StationError("The observation is not the current controller observation.")
        self.current_observation = None
        check_call(call, self.offered(observation))
        if not self.fresh(observation):
            return Result("stale_observation", call.name, {"observation_id": observation.observation_id})
        if call.name == "pause":
            self.phase = Phase.PAUSED
            return Result("paused", call.name)
        try:
            if call.name == "reobserve":
                self.recovery_observation_required = False
                fresh = self.observe(assess_retry=self.obstruction)
                return Result("observed", call.name, {"observation_id": fresh.observation_id,
                                                     "retry_alignment_clear": fresh.retry_alignment_clear})
            live = self.observe(assess_retry=self.obstruction)
            if self.action(live) != self.action(observation):
                return Result("precondition_changed", call.name, {"observation_id": live.observation_id})
            return self.perform(call)
        except Obstructed as error:
            if call.name != "place_vial":
                raise
            self.obstruction = self.recovery_observation_required = True
            return Result("obstructed", call.name, error.evidence)
        except StationError as error:
            self.phase = Phase.PAUSED
            return Result("paused", call.name, {"reason": str(error)})

    def perform(self, call):
        job = self.job
        phase = self.phase
        carry = None
        lift = None
        if phase is Phase.PICK:
            lift = self.station.pick_vial(job.source_slot)
        elif phase is Phase.PLACE:
            self.station.place_vial(job.target_slot)
        elif phase is Phase.CLOSE:
            self.station.close_lid(job.old_box)
        elif phase is Phase.REMOVE:
            carry = self.station.move_box_bimanual(job.old_box, job.table)
        elif phase is Phase.INSTALL:
            carry = self.station.move_box_bimanual(job.new_box, job.dock)
        elif phase is Phase.OPEN:
            self.station.open_lid(job.new_box)
        else:
            raise StationError("A terminal station state has no motion skill.")

        observed = self.observe()
        details = {"observation_id": observed.observation_id}
        old = self.box(observed, job.old_box)
        new = self.box(observed, job.new_box)
        if phase is Phase.PICK:
            accepted = (isfinite(lift.lifted_m) and lift.lifted_m >= self.acceptance.vial_lift_m and lift.grip_stable
                        and observed.held is True and self.slot(observed, job.source_slot).state == "empty")
            self.phase = Phase.PLACE
            details.update(asdict(lift))
        elif phase is Phase.PLACE:
            accepted = (observed.held is False and self.seated(observed)
                        and self.slot(observed, job.source_slot).state == "empty")
            self.phase = Phase.DONE if job.transfer_only else Phase.CLOSE
            self.obstruction = False
            details["target"] = asdict(self.slot(observed, job.target_slot))
            if accepted:
                self.placement = {"source_slot": job.source_slot, "target_slot": job.target_slot, **details}
                self.event("placement_verified", self.placement)
        elif phase is Phase.CLOSE:
            accepted = observed.held is False and self.box_at(old, job.dock) and self.lid_is_closed(old)
            self.phase = Phase.REMOVE
            details["box_evidence"] = asdict(old)
        elif phase is Phase.REMOVE:
            accepted = (observed.held is False and observed.dock_empty is True and self.box_at(old, job.table)
                        and self.lid_is_closed(old))
            self.phase = Phase.INSTALL
            details["box_evidence"] = asdict(old)
        elif phase is Phase.INSTALL:
            accepted = (observed.held is False and self.box_at(new, job.dock) and self.lid_is_closed(new)
                        and self.box_at(old, job.table))
            self.phase = Phase.OPEN
            details["box_evidence"] = asdict(new)
        else:
            accepted = (observed.held is False and self.box_at(new, job.dock) and self.lid_is_open(new)
                        and new.occupied_slots is not None and frozenset(new.occupied_slots) == job.new_box_load)
            self.phase = Phase.DONE
            details["box_evidence"] = asdict(new)
        if carry is not None:
            accepted = (accepted and carry.lifted_m >= self.acceptance.box_lift_m and carry.grip_stable
                        and 0 <= carry.slip_m <= self.acceptance.box_slip_m and carry.stable_at_goal_before_release)
            details.update(asdict(carry))
        if not accepted:
            self.phase = Phase.PAUSED
        return Result("verified" if accepted else "verification_failed", call.name, details)
