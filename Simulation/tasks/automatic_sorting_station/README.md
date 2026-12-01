# Automatic sorting station transfer

This Isaac Sim 5.1 task transfers a single vial from the red rack to the yellow rack.
The default transfer is red **J6** to yellow **F6** in the
[dual Piper-X scene](../../real2sim/sessions/automatic_sorting_station/dual_piper_revision_04/automatic_sorting_station.usda).
The USD layer references the packaged V4 scene and adds a separate Piper-X articulation
across the racks. Its mounting axis is 400 mm horizontally beyond the outer edge of the
open rack lids. A 220 × 120 × 12 mm mounting plate seats it on the existing perforated
platform. The second arm uses the stock AgileX gripper fingers and colliders from the
packaged Piper-X asset. It holds its standby pose with a 40 mm opening, and its
shapes are included in the first arm's collision planning. Select
`/World/Cameras/OppositeGripperCloseUp` in the viewport to inspect both jaws.
J6 has room between its neighbors along the forward-facing jaw axis. The original
F4 transfer hit adjacent vials in physical checks with that jaw direction.

The optical plate uses a 25 mm square pitch with nominal 6 mm openings for the M6 hole pattern.
It retains 24 columns, 36 rows and the existing edge margins, giving a 602 × 902 × 13 mm plate.
It sits directly on the wooden worktop. Board-mounted fixtures move up by 3 mm, along with both
robot mounting frames to maintain the calibrated relationship between the primary arm and the racks.

Run from the repository root using the installed Isaac environment.

```bash
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py
```

Pass `--gui` to see the live viewport on a machine with a desktop display. Use
`--source` and `--destination` to request another occupied red slot and empty yellow
slot. Each requested route must pass the planner and camera checks. Each run creates
a fresh directory under `outputs/automatic_sorting_station/`. The `--output` option
accepts a new directory.

## Complete sorting cycle

Use `--scan --video` to run the inspection, pickup, scan, placement, and inventory
update with a camera recording. FFmpeg with H.264 encoding is required for `--video`.

```bash
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py --scan --video
```

The robot observes the destination from a rack-aligned waypoint and moves along the
rack axes to inspect the source. The wrist keeps the same rack-squared yaw from
observation through pickup and lift. In that pose the D435 is on the rack-facing
side of the wrist. The source approach checks nearby jaw openings around 11 mm
and chooses a clear descent between the neighboring tubes.

At the scanner, the controller places a band of the tube inside the optical field.
It reads an EW-3200 frame at entry, then turns the held tube by 12 degrees per view
until the reader returns the requested identity. The planner checks the entire
motion to each view. A blocked direction can be retraced to try the other direction.
If the reachable angles produce no match, the run stops before committing inventory.
The tube label's initial azimuth is an independent test input and the scanner motion
uses the RGB read result to stop searching.

The controller restores the forward wrist angle at the scanner station. The arm
carries the vial to the destination with the same yaw it used for pickup.

Both rack lids open to at least 125 degrees from closed in the simulation. The
hinge transform carries the CAD mesh and its collider together.

After verified placement, the task writes `inventory.json` with the prior and new
location, scan time, update time, and current occupancy of both racks for this run.
The main view in `sorting_cycle.mp4` shows both arms from the first robot base's
left side, facing the EW-3200 reading window. The recording also shows the live wrist
view, scanner image, and record update. The raw reading image is saved as `scanner_read.png`.
Each attempted view is saved as `scanner_trial_*.png`. The scan report lists the
measured turn, angle and decoded identity for every attempted view.

The following run sets up a vial with the QR initially hidden from the scanner.

```bash
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py --scan --video --initial-vial-yaw-deg 145
```

## Motion

The state machine observes the scene, approaches the source, centers over its red rim,
descends vertically, closes and tests the grip with an 8 mm lift. It raises the vial clear
of the rack, travels to the other rack, aligns to two pairs of slot dividers, lowers
vertically into the opening, releases the vial, retreats and verifies seating.

The arm's translational and joint cruise targets are twice those in the previous
recorded cycle. For example, the scanner approach and transfer use 0.144 m/s,
and the angular target limit is 0.88 rad/s. The controller ramps the pace at both
ends of each checked path and supplies position and velocity targets to the
PhysX drives. The gripper and scanner use their task-specific timing.

The world vertical defines downward tool orientation. The Piper-X SDK flange's positive
Z axis points along world negative Z in the pick and place poses. The jaw direction
starts along a rack axis. In a complete sorting cycle, wrist reorientation occurs at
the scanner. The planner uses the authored USD joint frames and limits, works in
metres and radians, and checks sampled joint and Cartesian motion against the link,
fixture, camera, rack and vial collision models. PhysX contact reports and measured
joint positions provide runtime guards.

The forward stance uses a 6 mm axial adjustment toward the fingertips on the
simulated D435 mount. The bracket, housing, colliders, and optical frame move
together. The task reads the adjusted RGB hand-eye transform from the running
stage and records the forward offset and camera angle at pickup and placement.

The task checks the archived survey posture for collision. If the wrist bracket
overlaps the fourth link there, the simulation initializes at a checked standby
pose above the racks before motion starts. Coarse alignment uses the calibrated
rack frame when the stationary wrist view cannot see both ArUco tags. Live D435
RGB frames drive the fine XY corrections at both racks.

The native PhysX run uses a 0.25 N closing effort per slider during the hold, on top of
the gripper position command. This simulation setting was selected with short
physical lift probes. It is a joint effort command. The test uses PhysX vial poses to
measure lift, estimate the held tube's offset for collision planning, and verify the
outcome. Contact and tool geometry are simulated with the existing USD rig.

## Verification

`report.json` gives the outcome and terminal state, wrist alignment residuals,
physical grip evidence, motion check count, and measured vertical error. The run also
records measured joints, jaw travel, flange and vial motion in `trajectory.csv`,
along with the D435 and workstation snapshots.

Run the same task with an injected coarse XY error to exercise corrections at both racks.

```bash
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py --initial-xy-error-mm 1.5 -1.0
```

## Original transfer to the perforated plate

The opposite Piper-X pushes the loaded cover past its balance point. A passive hinge lets the cover settle.
Both arms approach above the closed cover, contact the opposed faces of the box body, and maintain a measured
squeeze while raising it out of the locating dock. They move it 190 mm toward the opposite arm and lower it onto
the adjacent perforated plate. The controller waits for plate contact before releasing. It measures the final
placement, support load, lid angle, and number of retained vials.

Build a separate USD layer and run the full task from the repository root. Use a fresh directory.

```bash
box_trial=outputs/automatic_sorting_station/cooperative_box_run
.venv/bin/python tasks/automatic_sorting_station/cooperative_scene.py \
  --output "$box_trial/model/cooperative_box_trial.usda"
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/cooperative_box.py \
  --scene "$box_trial/model/cooperative_box_trial.usda" \
  --output "$box_trial/run" --video
```

`report.json` records the first finger proximity and the first load-bearing lid contact separately. `contact_trace.csv`
records simulated cover angle, box pose, squeeze forces, and support forces. `box_transfer.mp4` shows an overview and a
detail view. A report with `status: incomplete` identifies the physical or planning guard that stopped the trial.

The moving box, passive lid, and 53 vials are separate physical bodies. The model uses the CAD shell volumes, a
polymer density estimate of 900 kg/m³, and the authored vial masses. The loaded mass is about 0.358 kg. The dock
and body static friction coefficients are 0.44 and 0.40, respectively, and the dynamic coefficients are 0.374 and
0.34. The revised hinge pose was fitted to the opened scene and the clearance of the closed CAD cover over the
vials. These parameters describe the simulation trial. The physical workstation has yet to supply measured values.

## White-table transfer and wrist views

The white top is 700 × 320 × 14 mm, fitted from the reference image using the green lid footprint for scale.
The photo-based layout places the short end beside the barcode scanner and runs the long edge along the
perforated plate. The four feet sit on the wooden worktop. The position and height are estimates. The green box
uses the yellow box's STEP shell and closed lid dimensions and carries the same nominal handling mass.

```bash
scanner_table=outputs/automatic_sorting_station/scanner_side_table_run
.venv/bin/python tasks/automatic_sorting_station/cooperative_scene.py \
  --white-table --seat-idle-cover --output "$scanner_table/model/cooperative_box_trial.usda"
```

The recorded two-arm transfer uses the `transfer-trial` layout and a seated idle red lid to clear the aisle.

```bash
table_trial=outputs/automatic_sorting_station/white_table_run
.venv/bin/python tasks/automatic_sorting_station/cooperative_scene.py \
  --white-table --white-table-layout transfer-trial --seat-idle-cover \
  --output "$table_trial/model/cooperative_box_trial.usda"
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/cooperative_box.py \
  --scene "$table_trial/model/cooperative_box_trial.usda" \
  --output "$table_trial/rollout" --video
```

The white-table trial doubles the nominal robot movement rates and retains the contact and seating guards.
The open hinge rests at its mechanical stop during approach. The opposite arm keeps its jaw axis parallel
to the hinge and pushes the top face through the full angular travel. The near-seat damper has zero spring
stiffness and zero target velocity. The report records the force near the mechanical seat, the angle bands
traversed under pressure, and the longest interval between force samples. Both arms then hold the box by
applying opposed lateral force. Release follows destination load detection. Video includes the side overview,
contact detail, and the two wrist camera streams.

To exercise the return direction, build a closed scene with `--park-yellow-xy-m 0.240 0.215` and
`--closed-bench`. Pass `--transfer table-to-dock` to the runner. It visually distinguishes the green payload
from the stationary yellow box and uses measured six-degree load pose for docking alignment. The calibrated dock
has a narrow insertion clearance. The controller checks the seating height and reduces the two holding forces
together while centering the box before the final retreat.

## V4 vial sequence

Use `--real-sequence` with the accepted station. The mode runs the two V4 observation poses, a dual-marker
occupancy survey, single-ID-4 refinement on the rack plane, and the original taught near-image pixels.
The simulated TCP depth is aligned to the documented 113 mm. The collision-checked camera bracket keeps its
6 mm axial standoff and the RGB projection uses the original hand-eye optical center. The simulation uses a
damped rack coupling for the jaw sliders. The 7 mm grip command maps to 5.9 mm in the CAD tip coordinates to
register the contact section. The two slider efforts total 1 N. Inspection and release commands keep their
documented apertures.

EAIK 1.2.2 must be available in the Isaac Python environment. A task-local dependency directory and
`PYTHONPATH` may be used for a separate installation.

```bash
vial_demo="$scanner_table/vial_station"
.venv/bin/python tasks/automatic_sorting_station/white_table.py \
  --box-trial "$scanner_table/model/cooperative_box_trial.usda" \
  --output "$vial_demo/automatic_sorting_station.usda"
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py --scene "$vial_demo/automatic_sorting_station.usda" \
  --real-sequence --source F1 --destination H2 --empty-fixture-slot \
  --placement-parallax-px 2.31 16.17 --video --gpu 3
```

The archived source snapshot has a tube at H2. The fixture flag deactivates that tube inside the simulation
session before the independent camera survey. F1 is a candidate source with clearance for the specified
13 mm approach. The near-view reference comes from F4. Aligned placement saves the measured flange pose
to `destination/aligned_pose.json`. Scanner receipt and placement verification write to the run-local SQLite
database. The trace contains PhysX joint effort in N·m. The simulation articulation has no motor electrical model.

`white_table.py --box-trial <white-table trial> --output <new station USD>` adds the table to the
dedicated vial-picking scene. `--placement-parallax-px` registers the rendered near-view feature to the
teaching coordinates. The H2 commissioning study used a raw-minus-teaching offset of
`(2.31, 16.17) px` from measured simulated grip geometry and the H2 divider plane. The run report
preserves both raw and registered features. The coordinate registration applies to this scene and camera setup.
The verified run with the code initially facing away used `--qr-label-yaw-deg 70 --scanner-down-tilt-deg 50`
with a fresh output directory. This reader calibration reduces the side load at the jaws during the rotary
scan. The code is read from the rendered scanner image, then the arm returns to its checked transport pose
before following the saved placement pose.

## Independent V4 skills

Use `run.py --v4-skills` to let the local station controller offer pickup and placement as separate
operations. The default selector calls Responses with `gpt-6.2-sol` at medium reasoning effort. Each
request contains a checked D435 keyframe, the current slot observations and the prior function result.
The oldest contributing D435 frame sets the observation age. The controller reacquires expired
observations and rechecks the selected skill against a fresh observation before moving. Placement
aligns the held vial above the opening and monitors J2 current and measured jaw force during descent.
If a neighboring cap occludes the middle of a divider, the close view also checks the visible ends.
When the hole remains unresolved, the drive can take additional views 2 mm to either side at the
clearance height. The measured hole must agree in color and depth before descent.
The native fixture uses a 0.20-second window for the two threshold crossings because the jaw response
can lag the current transient. A threshold trip stops the arm inside the motion callback. The jaws stay
closed if the transport supplies incomplete or stale feedback. The simulated H2 fixture uses a 188 mm
base-relative release height to shorten the fall, with a collision check of the full jaw opening sweep
before it removes the holding force. After release, aligned D435 depth and color verify the slot and
rim height. The seated-rim measurements use the dividers seen
in each D435 frame as their local reference and check their alignment in color and depth.
Successful verification writes
`vial_placement.json`. The existing `--real-sequence` entry point still records the scanner transaction
in SQLite. After scanning, it also measures the held vial and the destination again before invoking
the shared insertion motion.

Run the local integration with the Isaac Python environment and the EAIK dependency described above.

```bash
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py --scene "$vial_demo/automatic_sorting_station.usda" \
  --v4-skills --source F1 --destination H2 --empty-fixture-slot --offline-selector --video \
  --output outputs/automatic_sorting_station/v4_skills_next
```

`--insertion-obstruction` adds a physical stop beneath the target opening for the offline fixture test.
Its simulated reset is recorded in the report when the controller reobserves after a withdrawal.
The pickup gate uses the encoder trial-lift distance, held-gripper feedback, and a D435 depth
measurement of the shaft at the gripper. The run keeps the shaft keyframes for replay.
Offline simulation measures observation age in physics time. Online selection and physical drives
measure it with a monotonic clock.
`skills.jsonl` contains every offered call, observed state and result. The video includes the wrist
and overview views and shows the active skill and the terminal result. The simulation current model
and the grip and seating limits are recorded in
`report.json`. Real hardware requires locally commissioned current, force and camera calibration.

For an API key, install the OpenAI SDK in the runtime and provide `OPENAI_API_KEY` through the environment.
For ChatGPT plan usage, authorize the station in the browser with the sibling workspace's `GPT6-Control`
login tool. The workstation waits for a completed Responses stream. [Sign in with ChatGPT inference](https://developers.openai.com/siwc/token-sharing-open-source/models-and-inference)

```bash
PYTHONPATH="$PWD/../GPT6-Control/src${PYTHONPATH:+:$PYTHONPATH}" \
  ../GPT6-Control/.venv/bin/python ../GPT6-Control/scripts/chatgpt_login.py \
  --app-name 'Automatic Sorting Station' --config-dir "$HOME/.config/automatic-sorting-station"
```

Run `run.py` with `--chatgpt-plan` after the station has been granted plan usage. Keep the sibling
project's `src` directory on `PYTHONPATH` and add the credential directory to the option when using a
nondefault location.

`station_handover.prepare_station` binds the commissioned Piper/D435 transport to the same local
controller. The complete workflow additionally needs calibrated box motion, D435 body and lid
views, and the replacement load manifest. The default V4 skill invocation exercises the vial stages.
`RgbdCapture` carries the D435 exposure time and the synchronized encoder sample on the local
monotonic clock. Set `rgbd_encoder_max_skew_s` to the commissioned camera/encoder alignment limit.
`InsertionCalibration.release_height_m` is the base-relative flange height for guarded placement.
The transport binding defaults to the V4 193 mm height. A commissioned value requires clearance
for the held-vial descent, the jaw opening sweep, and the vertical retreat at that station.
During box motion the station checks D435 capture times and the earliest of the arm encoder and grip
feedback timestamps against `box_sample_max_age_s`. The timestamp check applies to support readings
used before releasing the box. Supply both signed vertical forces in `BoxTelemetry.arm_vertical_forces_n`
when available. The release gate uses their absolute sum, so an upward force on one side cannot mask
a downward force on the other.
Once D435 and the measured load confirm the destination support, the native drive adjusts the two
hand heights independently to reduce residual vertical force. It holds the supported box for a
second observation before opening the grip.

### Grip-force residual trials

`--grip-residual PATH` loads a frozen grip-force Q table for the full-replacement simulation. The policy
observes downward drift between the box and encoder pad frames, signed upward hand load and the previous
force offset. It starts after the trial lift has been verified. A modest positive offset is applied through
the existing bilateral clamp controller while the original motion and collision checks run. New force
requests expire when synchronized observations stop. The offset returns toward zero after the slip rate
stabilizes and is cleared before release or when the move stops.

The experiment uses case-local calibration for a 1.4 N maximum offset, a 13 N force-target limit, a
13.5 N measured force stop when boosting and independent per-hand reserve. Default V4 invocations keep
the baseline controller. A physical driver opting in through `prepare_station` must implement a
non-actuating `set_grip_force_offset` request with its commissioned actuator bounds and timeout.

On the native two-arm scene with the tagged replacement fixture, add `--lid-commissioning` to
exercise the same controller through `close_lid`. Placement must be verified before the opposite
arm can push the old cover. The D435 arm then moves to an oblique view that resolves the body
and lid tags independently. The run saves the new RGB-D observations and stops before the old
box transfer. `--video` records the vial and lid actions in the same run.

`loaded_replacement_scene.py` derives a cooperative trial with a distinct green body, passive
hinge and 100 individual vials. The derivative includes body and lid tag mounts and the expected
load. Select `--open-source` when the same scene will be used to observe and pick in the red rack.
The original cooperative commissioning scene may start with the red lid seated to clear the aisle.

Use `--box-replacement` to run all six skills on the scanner-side tagged scene with an open red rack.
The default box plan contains the scanner-side wrist approaches, carry waypoints and green lid contact
geometry. Pass a plan path after `--box-replacement` to use a different commissioned calibration.

```bash
replacement_trial=outputs/automatic_sorting_station/replacement_commissioning
.venv/bin/python tasks/automatic_sorting_station/cooperative_scene.py \
  --scene real2sim/sessions/automatic_sorting_station/dual_piper_revision_03/automatic_sorting_station.usda \
  --white-table --white-table-layout scanner-side --seat-idle-cover \
  --green-center-xy-m .632064 .176053 --output "$replacement_trial/base/cooperative_box_trial.usda"
.venv/bin/python tasks/automatic_sorting_station/loaded_replacement_scene.py \
  --scene "$replacement_trial/base/cooperative_box_trial.usda" --open-source --table-goal .790294 .060566 \
  --output "$replacement_trial/fixture/automatic_sorting_station.usda"
OMNI_KIT_ACCEPT_EULA=YES real2sim/envs/isaac51/bin/python \
  tasks/automatic_sorting_station/run.py --scene "$replacement_trial/fixture/automatic_sorting_station.usda" \
  --v4-skills --box-replacement --source F1 --destination H2 --empty-fixture-slot \
  --offline-selector --video --output "$replacement_trial/run"
```

Both arms share one motion clock during transport. The D435 measures the trial lift and tracks box
motion at both calibrated pad contact points. The wrist estimates must agree at the load center and
the measured grasp sites. For the yellow box, the native drive uses the calibrated dock plane with the
measured center and heading during the grip approach. It establishes a stable squeeze before taking
the trial reference and makes bounded corrections from the D435 and encoder estimates of the contact
points during the lift and carry. The station checks grip stability, settling height,
and vertical force at the hands before release. The green lid acceptance uses a wrist view of the
open stop and D435 measurements of the 100 vial rims. A stopped trial retains its recording as
`sorting_cycle_partial.mp4` and saves the last observed state and guard in `skills.jsonl` and
`report.json`.

## ACT collection and evaluation

The collection runner samples green box starts and yellow box goals independently inside the table footprint.
The default campaign collects 50 successful cases in each transfer direction. It keeps a receipt for
every attempt. `--resume` uses the saved geometry manifest, and `--resume-plan` can select a revised
manifest while preserving the completed receipts.
ACT data contain simulated robot feedback, active load pose, goal, contact state and both commanded
joint vectors at 20 Hz. Failed attempts are retained as evidence and excluded from imitation training.
Wrist images are recorded in video. The small ACT baseline takes state inputs.

```bash
.venv/bin/python tasks/automatic_sorting_station/box_campaign.py \
  --output outputs/automatic_sorting_station/white_table_demos --count 100 --gpus 2 3 4
python tasks/automatic_sorting_station/train_box_act.py \
  --data outputs/automatic_sorting_station/white_table_demos \
  --output outputs/automatic_sorting_station/white_table_act
.venv/bin/python tasks/automatic_sorting_station/box_campaign.py \
  --output outputs/automatic_sorting_station/white_table_act_test \
  --policy outputs/automatic_sorting_station/white_table_act/policy.ts --gpus 2 3 4
```

Run the trainer with a Python environment containing PyTorch. The trainer uses a conditional VAE,
transformer action queries, and masked 20-step reconstruction of the absolute joint commands. The split
keeps complete demonstrations together. Closed-loop evaluation supplies measured station state and
elapsed time. During cover contact the controller projects the learned commands onto the measured hinge
path and regulates force through seating. The held-out native tests use separate placement bands and
record both wrist feeds and the physical placement check.

Pass `--contact-executor` to the evaluation campaign to run ACT approach proposals with the station's
contact skills. The policy must propose the correct lid approach and both opposed grasp poses before
the corresponding skills run. The episode receipt records the accepted proposals and the physical
force, lift and seating checks.

Train with `--approach-proposals` to supervise those approach goals directly from the verified
demonstration phases. This checkpoint predicts the next approach from the observed station state.
Its predicted grip joints seed the collision-checked inverse kinematics, and the contact controller
executes the closure, synchronized lift and release. Evaluate this checkpoint with `--contact-executor`.

## Scanner-side replacement with LeRobot

`cooperative_box.py --transfer replacement` runs both moves in one PhysX state. The arms close the loaded
yellow box, place it on the scanner-side table, withdraw, then seat the green box in the vacated dock.
The report records the support checks for both loads. `replacement_campaign.py` collects complete successes
at 20 Hz and keeps a receipt for every attempted placement. A carry route gives the lift above the start and
any intermediate XY waypoints. `via_xy_and_lift_m` waypoints set a different lift during the carry, with the
lift measured from the starting support height.

`lerobot_box.py prepare --full` exports consecutive expert joint states and commands as a LeRobotDataset.
It also derives three approach segments per replacement for training and splits them by their source
replacement. The LeRobot ACT policy uses measured joint positions and gripper openings, commanded box
coordinates and the requested approach. Its targets seed the checked inverse kinematics. The force and
support controllers execute the contact motion and verify the release and seating.

Train with the official `lerobot-train --policy.type=act` entry point. `lerobot_box.py select` selects a
checkpoint by validation error and packages the official action pipeline for Isaac Sim. Run
`replacement_campaign.py --policy <policy.ts>` on separate cases to test the complete policy-controlled
replacement and record physical results from the simulator.

## Side D455 and vision-and-torque residual

Pass `--side-d455` to either station runner. The modeled RGB-D sensor appears at
`/World/Cameras/StationSideD455`. Its image and calibration are saved with the run.
With `--video` it supplies the overview.

On a calibrated green-box scene, train from independent `--record-vision-torque` runs
that include different squeeze actions. The recorder writes both wrist RGB-D streams,
side RGB-D, encoder-derived contact centers, and the twelve rotary-joint torques.
The learner uses the measured box-to-hand motion for the simulated slip reward.

```bash
real2sim/envs/isaac51/bin/python tasks/automatic_sorting_station/train_vision_torque_residual.py \
  --train <exploration-run> <exploration-run> --validation <independent-run> --output <new-directory>
```

Pass the resulting `policy.json` with `--vision-torque-residual` on the V4 box replacement
or the guarded LeRobot ACT replacement. The network observes downward motion from each camera,
the change in each measured joint torque since grasp stabilization, and the previous correction.
It requests an additional opposed infeed of up to 0.15 mm per arm during lift and carry.
The runtime limits the rate and rejects ambiguous or stale observations before issuing a new
increase. The station's existing collision, grasp and release checks still apply.

The residual can run on CPU with its NumPy checkpoint and sensor preprocessing. The real
hardware adapter must supply time-aligned wrist and side RGB-D, measured joint torque, and
an interface for bounded opposed infeed. The Isaac simulation still supplies its native
contact and support signals to the base box-transfer controller and its verification gates.
