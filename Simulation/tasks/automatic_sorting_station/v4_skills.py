"""V4 vial skills and the Isaac Sim commissioning entry point."""

from dataclasses import asdict
import json
from time import monotonic

import numpy as np

from place_vial import GripCalibration, InsertionCalibration
from responses_selector import MODEL, REASONING_EFFORT, ResponsesSelector
from station_geometry import MotionError
from station_skills import Acceptance, Job, Observation, Phase, StationController, StationError, ToolCall
from station_vision import StationVision, held_vial_bottom, oldest_capture_time


class VialStation:
    """Use the same acceptance inputs for a simulated or physical V4 drive."""

    def __init__(self, drive, vision, job, grip, insertion, *, tip_in_flange, vial_radius_m,
                 evidence=None, seating_frames=None, test_reset=None, box_vision=None, clock=monotonic):
        self.drive = drive
        self.vision = vision
        self.job = job
        self.grip = grip
        self.insertion = insertion
        self.tip_in_flange = np.array(tip_in_flange, dtype=float)
        if (self.tip_in_flange.shape != (3,) or not np.isfinite(self.tip_in_flange).all()
                or not np.isfinite(vial_radius_m) or vial_radius_m <= 0.):
            raise ValueError("The held-vial vision needs a calibrated gripper tip and vial radius.")
        self.vial_radius_m = vial_radius_m
        self.evidence = evidence or (lambda name, jpeg: None)
        self.seating_frames = seating_frames or (lambda name, frames: None)
        self.test_reset = test_reset
        self.box_vision = box_vision
        self.clock = clock
        self.serial = 0
        self.rack = None
        self.slots = {}
        self.insertion_evidence = None

    def observe(self, phase, *, retry_alignment=False):
        if phase not in {Phase.PICK, Phase.PLACE}:
            raise StationError("The V4 vial drive has no box motion backend.")
        self.drive.observation_pose()
        first = self.drive.keyframe()
        frames = [first]
        stamp = self.clock()
        if phase is Phase.PLACE or self.box_vision is not None:
            self.drive.settle(0.20)
            frames.append(self.drive.keyframe())
        held = self.grip.held(self.drive.insertion_feedback())
        try:
            rack, slots = self.vision.inspect(frames, self.job.source_slot, self.job.target_slot,
                                              measure_top=phase is Phase.PLACE)
        except MotionError:
            rack, slots = None, {}
        self.rack, self.slots = rack, slots
        boxes, dock_empty = self.box_vision.inspect(frames) if self.box_vision is not None else ({}, None)
        clear = None
        target = slots.get(self.job.target_slot)
        if retry_alignment:
            clear = False
            if held is True and target is not None and target.state == "empty":
                if self.test_reset is not None:
                    self.test_reset()
                try:
                    _, _, frame = self.drive.observe_opening_while_held(target.center_m, rack[:3, :2])
                except MotionError:
                    pass
                else:
                    frames.append(frame)
                    clear = self.grip.held(self.drive.insertion_feedback()) is True
        self.serial += 1
        observation_id = f"obs_{self.serial:03d}"
        jpeg = tuple(frame.jpeg() for frame in frames)
        for i, image in enumerate(jpeg):
            self.evidence(f"{observation_id}_{i + 1}.jpg", image)
        if phase is Phase.PLACE and target is not None and target.state == "occupied":
            self.seating_frames(observation_id, frames)
        pose = tuple(tuple(row) for row in rack.tolist()) if rack is not None else None
        return Observation(observation_id, oldest_capture_time(frames, stamp), jpeg, slots=slots, boxes=boxes, held=held,
                           dock_empty=dock_empty, retry_alignment_clear=clear, rack_pose_world=pose)

    def pick_vial(self, source_slot):
        if source_slot != self.job.source_slot:
            raise StationError("The source is outside the configured V4 job.")
        lift = self.drive.pickup(self.grip)
        frames = []
        name = f"obs_{self.serial:03d}_held_lift"
        for attempt in range(3):
            frame = self.drive.keyframe()
            frames.append(frame)
            try:
                held_vial_bottom(self.vision, frame, self.tip_in_flange, self.vial_radius_m)
            except MotionError:
                if attempt < 2:
                    self.drive.settle(.08)
                continue
            self.evidence(f"{name}.jpg", frame.jpeg())
            self.seating_frames(name, frames)
            return lift
        self.seating_frames(name, frames)
        raise MotionError("The D435 could not verify the shaft of the vial after the trial lift.")

    def place_vial(self, target_slot):
        target = self.slots.get(target_slot)
        if target_slot != self.job.target_slot or target is None or target.state != "empty":
            raise StationError("The V4 target needs a fresh empty-slot observation.")
        alignment, frame = self.drive.align_held_destination(target.center_m, self.rack[:3, :2],
                                                            self.insertion.release_height_m)
        self.evidence(f"obs_{self.serial:03d}_held_alignment.jpg", frame.jpeg())
        self.insertion_evidence = self.drive.guarded_place(alignment, self.insertion, self.grip)


class OfflineSelector:
    """Deterministic driver for local integration tests and simulation recordings."""

    @staticmethod
    def select(instruction, observation, tools):
        tool = tools[0]
        return ToolCall(tool["name"], {name: prop["enum"][0] for name, prop in
                                      tool["parameters"]["properties"].items()})

    @staticmethod
    def result(result):
        pass


def run_vial_skills(sequence, *, lid_drive=None):
    output, args, report = sequence.output, sequence.args, sequence.report
    clock = sequence.observation_clock
    box_sample_max_age_s = 2.0
    new_box_load = frozenset(lid_drive.params["green_vial_slots"]) if args.box_replacement else frozenset()
    if args.box_replacement and len(new_box_load) != 100:
        raise ValueError("Replacement requires the calibrated full 100-vial box.")
    job = Job(sequence.source_slot, sequence.dest_slot, args.instruction,
              transfer_only=lid_drive is None, new_box_load=new_box_load)
    grip = GripCalibration(.12, .004, .009)
    # The integrated fixture can report a motor transient before jaw force settles.
    # Free descent stayed below .21 A/s and .003 N in the same fixture.
    # Use the measured lower release endpoint for H2.
    release_height = .188 if sequence.dest_slot == "Rack_B/H2" else .193
    insertion = InsertionCalibration(.07, .015, .65, .04, .005, coincidence_window_s=.20,
                                     release_height_m=release_height)
    acceptance = Acceptance(.047, .00105, .00055, .027, .002, 2.0, 70.0)
    report["skill_controller"] = {
        "selector": "offline" if args.offline_selector else "responses_api",
        "authorization": "chatgpt_plan" if args.chatgpt_plan else (None if args.offline_selector else "api_key"),
        "requested_model": None if args.offline_selector else MODEL,
        "requested_reasoning_effort": None if args.offline_selector else REASONING_EFFORT,
        "observation_clock": "simulation" if args.offline_selector else "monotonic",
        "observation_max_age_s": 60.0,
        "box_motion_sample_max_age_s": box_sample_max_age_s if args.box_replacement else None,
        "insertion": asdict(insertion), "grip": asdict(grip), "acceptance": asdict(acceptance),
    }
    report["feedback"]["motor_current"] = "projected PhysX J2 effort / effective geared torque constant (2 N m/A)"
    report["feedback"]["gripper_force"] = "minimum bilateral mean contact force over sixteen physics ticks"
    feedback = output / "keyframes"
    feedback.mkdir()

    def save_seating_frames(observation_id, frames):
        np.savez_compressed(feedback / f"{observation_id}_rgbd.npz",
                            bgr=np.stack([frame.bgr for frame in frames]),
                            depth_m=np.stack([frame.depth_m for frame in frames]),
                            world_from_flange=np.stack([frame.world_from_flange for frame in frames]))

    data = {"d435": {"intrinsics_px": sequence.vision.K, "image_wh": sequence.vision.resolution,
                     "sdk_flange_from_color_optical": sequence.vision.flange_from_camera}, "rack": sequence.vision.rack}
    vision = StationVision(data, sequence.rack_plane_z)
    box_vision = None
    model_file = args.scene.with_name("model_parameters.json")
    if model_file.is_file():
        profile = json.loads(model_file.read_text()).get("d435_box_tags")
        if profile and all("body_from_slot_grid" in box for box in profile["boxes"].values()):
            from box_vision import BoxVision

            box_vision = BoxVision.from_profile(vision, profile, horizontal_m=.004, vertical_m=.003, rotation_deg=3.0)
    plant = VialStation(sequence, vision, job, grip, insertion,
                        tip_in_flange=sequence.model.grasp_in_flange, vial_radius_m=sequence.vial_radius_m,
                        evidence=lambda name, jpeg: (feedback / name).write_bytes(jpeg),
                        seating_frames=save_seating_frames,
                        box_vision=box_vision,
                        test_reset=sequence.task.clear_test_stop if args.insertion_obstruction else None,
                        clock=clock)
    vials = plant
    terminal = Phase.DONE
    if lid_drive is not None:
        from box_skills import BoxStation

        grip_residual = None
        grip_event = None
        if getattr(args, "grip_residual", None) is not None:
            from grip_residual import GripResidual

            grip_residual = GripResidual.load(args.grip_residual)
            updates = []
            report["grip_residual"] = {"policy": str(args.grip_residual), "sha256": grip_residual.sha256,
                                       "updates": updates}

            def grip_event(sample, slip_rate, offset):
                updates.append({**asdict(sample), "filtered_downward_rate_mm_s": slip_rate, "offset_n": offset})

        if box_vision is None:
            raise ValueError("Lid commissioning requires the D435 box and hinge profile.")
        if args.box_replacement:
            lid_drive.configure(box_vision)
            hinges, moves = lid_drive.hinges, lid_drive.moves
            report["feedback"]["box_grippers"] = (
                "normal force and signed vertical force from gripper contact impulses, "
                "with jaw travel measured by the articulation encoders"
            )
        else:
            hinges, moves = {(job.old_box, False): lid_drive.motion}, {}
            terminal = Phase.REMOVE
        plant = BoxStation(vials, lid_drive, box_vision, job, acceptance, hinges, moves, clock=clock,
                           motion_sample_max_age_s=box_sample_max_age_s, grip_residual=grip_residual,
                           grip_event=grip_event)
    with (output / "skills.jsonl").open("w", buffering=1) as journal:
        def event(name, fields):
            journal.write(json.dumps({"event": name, **fields}, ensure_ascii=False, allow_nan=False) + "\n")
            if name == "call":
                report["skill_controller"]["active_skill"] = fields["name"]
            elif name == "placement_verified":
                record = {"state": "placed_verified", **fields}
                pending = output / "vial_placement.json.pending"
                pending.write_text(json.dumps(record, indent=2) + "\n")
                pending.replace(output / "vial_placement.json")
                report["inventory_update"] = {"file": "vial_placement.json", **record}
            elif name == "result":
                report["skill_controller"].pop("active_skill", None)
                report["skill_controller"]["last_result"] = fields

        selector = (OfflineSelector() if args.offline_selector
                    else ResponsesSelector(chatgpt_plan=args.chatgpt_plan, event=event))
        controller = StationController(plant, job, acceptance, observation_max_age_s=60.0, clock=clock, event=event)
        phase = controller.run(selector, until_phase=terminal)
        report["skill_controller"].update(phase=phase.value, insertion_feedback=vials.insertion_evidence,
                                          commissioning_through_lid=terminal is Phase.REMOVE,
                                          full_box_replacement=bool(args.box_replacement))
        if phase is not terminal:
            raise MotionError("V4 skill controller paused. See skills.jsonl for the observed state.")
        sequence.settle(0.75)
