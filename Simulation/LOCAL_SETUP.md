# Automatic Sorting Station simulation baseline

The checkout is based on Real2Worlds2Real commit `576cbd561ad1853ee90b9a4c331d3029ee499687`. It includes the real-to-simulation harness, calibrated scene reconstruction, policy station, end-to-end workflow, and upstream robot and example assets. [Upstream source](https://github.com/real2worlds2real/real2worlds2real/tree/576cbd561ad1853ee90b9a4c331d3029ee499687)

## Start a shell in the project

From the checkout root, run these commands in Bash.

```bash
source .venv/bin/activate
source env.sh
source real2sim/.env.local

real2sim-harness doctor
calibrated-scene-reconstruction schemas
astra-station --help
astra-e2e schemas
```

`real2sim/.env.local` selects the local PhysX 5.1 profile and the project’s Isaac Lab 2.3.0 checkout. It also supplies the Isaac Python path to `real2sim/tools/run_isaac.sh` and the scene runner built from the upstream PhysX 5.1 template.

## Environment layout

| Path | Purpose |
| --- | --- |
| `.venv` | Python 3.12 host environment for the three local packages |
| `real2sim/envs/isaac51` | Python 3.11 environment for Isaac Sim 5.1 and Isaac Lab 2.3 |
| `real2sim/envs/recon` | Python 3.11 environment for CUDA scene reconstruction |
| `real2sim/.tools/newton-hybrid` | Isolated Newton 1.7.0 and Warp 1.17.0 overlay for the standalone Newton routes |
| `real2sim/third_party/blender/current` | Blender 4.5.15 LTS from the official SHA-256-verified archive |
| `real2sim/.tools/ffmpeg` | FFmpeg and FFprobe 8.1 from the same Linux build, with `zscale` and `libx264` |
| `examples/assets` | Five upstream USDZ scenes |
| `real2sim/assets/robots` | Bundled robot models, meshes, and license notices |
| `outputs/setup` | Local setup logs and environment checks |

The CUDA setup uses the host’s CUDA 12.8 toolkit via `real2sim/envs/cuda128`. It targets compute capability 8.9 for this machine’s Ada GPUs. The reconstruction environment uses OpenCV 4.14.0.94 to satisfy the main package’s `<5` dependency. `outputs/setup/requirements-recon-compatible.txt` records the adjusted inputs alongside the upstream lock in `real2sim/setup/`.

All 14 recursive Git submodules are checked out at their recorded commits. The Depth Anything 3 documentation image `assets/images/da3_teaser.png` remains an LFS pointer because the upstream object endpoint returned HTTP 404. See `outputs/setup/submodules.log` and `outputs/setup/lfs-assets.log`.

## Check PhysX headlessly

After activating the shell as above, run the upstream check on an available GPU. `cuda:0` is the first GPU visible to the process.

```bash
real2sim/scripts/run_isaac_sim51.sh \
  /workspace/real2sim_harness/scripts/isaac_physx_smoke.py --viz none --device cuda:0
```

The included check steps a falling cube against a floor collider and tracks a driven hinge. `examples/README.md` describes opening the USDZ scenes in Isaac Sim. [Isaac Sim 5.1 profile](real2sim/docs/ISAAC_SIM_51.md)

Isaac Sim prompts for its license on first launch. After accepting it, set `OMNI_KIT_ACCEPT_EULA=YES` on the command for an unattended run. [NVIDIA Python environment installation](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html)

## Local verification

- The three host packages passed `pip check`. The four command entry points responded, and both schema outputs parsed as JSON. [Host dependency check](outputs/setup/host-pip-check.log)
- Blender saved and reopened a scene. FFmpeg resized and encoded a clip with `zscale` and `libx264`, and FFprobe read the five H.264 frames. [Blender check](outputs/setup/blender-smoke.log) [FFmpeg test clip](outputs/setup/ffmpeg-smoke.mp4)
- OpenUSD opened all five upstream USDZ scenes. The Franka URDF resolved all 22 of its mesh references, and OpenUSD resolved the Vega assembly layers. [USDZ check](outputs/setup/openusd-smoke.log) [Franka check](outputs/setup/robot-smoke.log)
- Isaac Sim 5.1 and Isaac Lab 2.3 passed `pip check` and the 240-step GPU PhysX smoke test. The cube settled at 0.050 m and the hinge reached 0.350 rad. [PhysX log](outputs/setup/isaac-physx-smoke.log)
- PyTorch ran a CUDA matrix multiply. PyTorch3D loaded its native module, nvdiffrast rasterized a triangle on CUDA, and Warp allocated and read back a GPU array. [CUDA check](outputs/setup/cuda-smoke.log) [Reconstruction extensions check](outputs/setup/recon-extension-smoke.log) [Newton and Warp check](outputs/setup/newton-smoke.log)
- The reconstruction environment loaded PyTorch3D, nvdiffrast, Kaolin, gsplat, spconv, Open3D, the MoGe-2 model class, and the SAM 3 model class, then ran a CUDA calculation. [Reconstruction log](outputs/setup/recon-smoke.log)

The host, Isaac, and reconstruction package snapshots are in `outputs/setup/*-freeze.txt`. The local Isaac environment uses setuptools 80.9.0 for the upstream `flatdict` build and wheel 0.45.1 for compatibility with the simulator's `packaging` pin.

The editable MoGe installation follows the upstream setup script for MoGe-2 inference. The dependency checker reports the MoGe-3 `flex-gemm` dependency as missing. [MoGe metadata check](outputs/setup/recon-pip-check-with-moge.log) [Upstream reconstruction setup](real2sim/setup/setup_env.sh)

## Local SAM checkpoints

Both installations were downloaded directly from ModelScope with proxies disabled. Each file was checked against the source SHA-256 and the corresponding upstream Git object or Git LFS pointer.

| Model | Project-relative path | Verification |
| --- | --- | --- |
| SAM 3 | `real2sim/.tools/checkpoints/sam3/` | [Manifest](outputs/setup/sam-weights/sam3-direct-manifest.json) · [Offline CUDA segmentation](outputs/setup/sam-weights/sam3-gpu-validation.json) |
| SAM 3D Objects | `real2sim/third_party/sam-3d-objects/checkpoints/hf/` | [Manifest](outputs/setup/sam-weights/sam3d-objects-direct-manifest.json) · [CUDA mesh and Gaussian export](outputs/setup/sam-weights/sam3d-gpu-validation.json) |

The calibrated reconstruction code picks up the local SAM 3 Transformers package by default. It contains `model.safetensors`, the processor, and the tokenizer. Use `SCENE_RECONSTRUCTION_SAM3_MODEL` to select a different checkpoint. For the standalone `real2sim/scripts/segment_reference_views.py` CLI, pass the local directory as `--weights`.

The SAM 3D Objects worker reads `checkpoints/hf/pipeline.yaml` and uses the per-pixel 3D points supplied by the reconstruction stage or its `--inputs` bundle. The DINOv2 dependency is in the machine's existing Torch Hub cache. The local loader selects the cached `main` branch explicitly. Standalone single-image inference uses an additional depth model when it has to estimate its own pointmap. [Worker entry point](real2sim/src/calibrated_scene_reconstruction/core/perception/sam3d.py) [DINOv2 verification](outputs/setup/sam-weights/dinov2-direct-validation.json) [Upstream setup](real2sim/docs/INSTALLATION.md)

The CUDA export check used an upstream example image and mask with a synthetic pointmap. The worker exported a textured GLB and Gaussian PLY, and both reopened successfully. [Textured GLB](outputs/setup/sam-weights/sam3d-gpu-sample/raw.glb) [Gaussian PLY](outputs/setup/sam-weights/sam3d-gpu-sample/splat.ply)

## Inputs for building the sorting station

Start with a top-down layout that shows the main dimensions, infeed direction, actuator, and bin positions. Record the rule that maps each workpiece to a bin and the condition that counts as a completed sort.

- For a real station, capture the fixed layout from overlapping views, including overhead and side views. Include a calibration board of known size for metric alignment. Record the robot model and joint readings from the capture if using the robot to align the scene. Camera calibration and pose estimation establish the shared frame. SAM 3 supplies masks and SAM 3D Objects can supply candidate object geometry. Review the assets and their contact surfaces before composing the USD stage. [Metric twin workflow](real2sim/docs/scene/twin_pipeline.md)
- For a design or CAD model, assemble a USD stage in metres with Z up. Build the table, infeed or conveyor, bins, workpieces, and actuator. Give fixed equipment colliders and assign mass, friction, and rigid-body colliders to movable parts. For a belt, enable the Conveyor Belt utility in Isaac Sim and set the belt's local direction and speed. Run a small scripted sort and verify that each workpiece settles inside its expected bin. [Runnable USDZ examples](examples/README.md) [PhysX profile](real2sim/docs/ISAAC_SIM_51.md) [Isaac Sim Conveyor Belt utility](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/digital_twin/warehouse_logistics/ext_isaacsim_asset_gen_conveyor.html)

The end-to-end request templates are under `configs/workflow/`. Use the station harness when adding controller, collection, or policy tasks to the scene. [Station task contract](policy_development/docs/station_harness.md)

## Preliminary tube sorting workstation

The first prototype contains a bench, two 10 × 10 racks with perforated collision geometry, four sample tubes, and three cameras. The rack count and grid come from the task. The bench, rack positions, materials, 20 mm pitch, 18 mm openings, and 16 × 100 mm tube bodies were provisional. [Prototype parameters](real2sim/configs/automatic_sorting_station/station.json) [Example 16 × 100 mm tube](https://ecatalog.corning.com/life-sciences/b2c/US/en/Glassware/Tubes%2C-Glass/PYREX%C2%AE-Culture-Tube%2C-Rimless/p/9820-16)

Open `automatic_sorting_station.usdz` for a single portable file. The editable `automatic_sorting_station.usda` references `tube_rack.usda` alongside it. Isaac Sim 5.1 headlessly checked all 200 openings and dropped four tubes through the guides into their assigned wells. [Scene package](real2sim/sessions/automatic_sorting_station/prototype/automatic_sorting_station.usdz) [Rack detail](real2sim/sessions/automatic_sorting_station/prototype/verification/rack_detail.png) [PhysX report](real2sim/sessions/automatic_sorting_station/prototype/verification/report.json)

Rebuild and check a revision from the project root with an unused output path.

```bash
station=real2sim/configs/automatic_sorting_station
revision=real2sim/sessions/automatic_sorting_station/revision
.venv/bin/python "$station/agent/build_station.py" --output "$revision"
real2sim/envs/isaac51/bin/python "$station/agent/check_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" --output "$revision/verification"
```

## Photo-aligned workstation with Piper-X

The photo-aligned revision uses four original images. ArUco marker 4 sits beside the red box and marker 3 sits beside the yellow box. Their relative poses establish the camera comparison. A 50 mm black marker side supplies the provisional scale. The table, mounting dimensions and wrist camera parameters can be updated when measured values are available. The two square-grid boxes have 100 wells each and load 62 and 54 vials at the observed locations. The surrounding room and accessory housings use simplified geometry. [Scene parameters](real2sim/configs/automatic_sorting_station/observed_station.json) [Camera fit](real2sim/sessions/automatic_sorting_station/references/review/camera_calibration.json) [Occupancy review](real2sim/sessions/automatic_sorting_station/references/review/caps_labelled.jpg)

Open the USDZ in Isaac Sim 5.1. The USD with adjacent layers and wood texture is the editable composition. The fixed-base Piper-X uses the local acquisition project's URDF and meshes, with portable USD Preview Surface materials. The original license and source hashes accompany the scene. [Portable scene](real2sim/sessions/automatic_sorting_station/photo_revision_02/automatic_sorting_station.usdz) [Editable stage](real2sim/sessions/automatic_sorting_station/photo_revision_02/automatic_sorting_station.usda) [Piper-X provenance](real2sim/sessions/automatic_sorting_station/photo_revision_02/piper_x_provenance.json) [License](real2sim/sessions/automatic_sorting_station/photo_revision_02/Piper-X-LICENSE.txt)

Isaac Sim checked all 200 well openings, four drop-and-settle trials, motion and return on all six arm axes, and synchronized gripper opening and return. The rendered corners of the two ArUco markers matched the same-angle photos with 0.44–0.74 px RMS error at 1200 × 900. This error measures image alignment at the markers. [Runtime report](real2sim/sessions/automatic_sorting_station/photo_revision_02/verification/report.json) [Rendered overview](real2sim/sessions/automatic_sorting_station/photo_revision_02/verification/overview.png) [Photo comparison](real2sim/sessions/automatic_sorting_station/photo_revision_02/photo_review/matched_views.jpg)

## Aligned workstation with D435 and QR scanning

Open the third photo revision in Isaac Sim 5.1. Both racks share a baseline parallel to the worktop. The marker plates and scanner stand are aligned with the table axes. The rear supply boxes and left lamp assembly were removed. [Portable scene](real2sim/sessions/automatic_sorting_station/photo_revision_03/automatic_sorting_station.usdz) [Editable stage](real2sim/sessions/automatic_sorting_station/photo_revision_03/automatic_sorting_station.usda) [Overview](real2sim/sessions/automatic_sorting_station/photo_revision_03/verification/overview.png) [Top view](real2sim/sessions/automatic_sorting_station/photo_revision_03/verification/overhead.png)

The wrist uses the RealSense ROS D435 CAD mesh. The USD packages this mesh with the station. The RGB and ideal depth views use nominal fields of view, with an estimated downward mounting angle. The source revision, conversion hashes, and license accompany the scene. [Official asset](https://github.com/realsenseai/realsense-ros/blob/960306819f45006ca3f903aa046bed32c509679a/realsense2_description/meshes/d435.dae) [D435 provenance](real2sim/sessions/automatic_sorting_station/photo_revision_03/d435_provenance.json) [D435 license](real2sim/sessions/automatic_sorting_station/photo_revision_03/D435-LICENSE.txt)

Each vial has a synthetic QR label keyed to its initial well. `A0101` identifies the vial that starts in row 1, column 1 of the red rack. The scanner decodes RGB pixels from its `ReadingView` camera. The demo holds two vials in front of the scanner at 70 and 95 mm. It also checks the empty view and a vial rotated away from the scanner. [Scanner report](real2sim/sessions/automatic_sorting_station/photo_revision_03/scanner_check/report.json) [Layout, motion and D435 capture report](real2sim/sessions/automatic_sorting_station/photo_revision_03/verification/report.json)

Run the scanner demo from the project root. Pass `--gui` in place of `--demo OUTPUT` on a machine with a display to read codes while the simulation runs. In a control script, create `BarcodeReader` after resetting the world, then call `read()` after a rendered simulation step. The class returns the decoded text and RGB frame. [Scanner entry point](real2sim/configs/automatic_sorting_station/agent/scan_station.py)

```bash
station=real2sim/configs/automatic_sorting_station
session=real2sim/sessions/automatic_sorting_station
revision="$session/photo_revision_03"
real2sim/envs/isaac51/bin/python "$station/agent/scan_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" --demo "$revision/scanner_demo_next"
```

Rebuild in a fresh directory using the stored camera fit and D435 asset.

```bash
station=real2sim/configs/automatic_sorting_station
session=real2sim/sessions/automatic_sorting_station
revision="$session/photo_revision_next"
.venv/bin/python "$station/agent/build_observed_station.py" \
  --photos "$session/references/photos" \
  --calibration "$session/references/review/camera_calibration.json" \
  --robot "$session/piper_x_urdf_import/robot.usd" \
  --d435 "$session/d435_asset/d435.usdc" --output "$revision"
real2sim/envs/isaac51/bin/python "$station/agent/verify_observed_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" --output "$revision/verification"
```

## V4 workstation with measured layout and STEP parts

Open `cad_revision_04` in Isaac Sim 5.1. The scene includes the V4 D435 bracket, both custom moving fingers, two rack docks, two marker holders, and two STEP box bodies with their lids posed open. The portable USDZ includes the converted meshes, Piper-X, D435 housing, and textures. [Portable scene](real2sim/sessions/automatic_sorting_station/cad_revision_04/automatic_sorting_station.usdz) [Editable composition](real2sim/sessions/automatic_sorting_station/cad_revision_04/automatic_sorting_station.usda) [STEP provenance](real2sim/sessions/automatic_sorting_station/cad_revision_04/cad/step_provenance.json)

The 11-18 normal F6 record supplies the rack transform relative to the robot base, the 190 mm box spacing, the 12.545 mm pitch, the 12.095 mm openings, and the 52.5 mm ArUco markings. The recorded 640 × 480 RGB frame yields the 62 and 53 occupied positions using the documented HSV rules. The robot starts at the recorded survey seed. Its SDK flange and 113 mm TCP are distinct reference frames. The wrist RGB view uses the recorded intrinsics and hand-eye transform. [Input guide](real2sim/sessions/automatic_sorting_station/references/v4/simulation_scene_reference.md) [V4 parameters](real2sim/configs/automatic_sorting_station/v4_station.json) [Scene evidence](real2sim/sessions/automatic_sorting_station/cad_revision_04/v4_scene_evidence.json)

The box STEP is a closed solid. Open CASCADE separates the bin and recovers the complete lid from the original solid, including its sleeve. The assembled lid has clearance behind the first row. The mounting pose of each separate STEP part follows the mating surfaces, the reference frame and the photo. The tabletop height, the box floor insert, the finger zero point, and the friction remain simulation inputs. F6 contact replay requires physical measurements of the vial, the seating depth, the finger-to-vial alignment and the contact properties. D415 side-camera placement also requires a measured pose. [STEP converter](real2sim/configs/automatic_sorting_station/agent/import_station_step.py) [V4 builder](real2sim/configs/automatic_sorting_station/agent/build_v4_station.py)

The Isaac Sim check compares marker pixels to the recorded wrist image, checks the 200 well openings and four drop trials, and moves all six arm axes and the two CAD fingers. The scanner demo reads two different test QR codes and tests the empty and reversed cases. [Wrist comparison](real2sim/sessions/automatic_sorting_station/cad_revision_04/verification/wrist_comparison.jpg) [Assembly and motion report](real2sim/sessions/automatic_sorting_station/cad_revision_04/verification/report.json) [Scanner report](real2sim/sessions/automatic_sorting_station/cad_revision_04/scanner_check/report.json)

From the project root, convert the five STEP sources and build into fresh directories. The local OCP target contains `cadquery-ocp-novtk==7.9.3.1.1`.

```bash
station=real2sim/configs/automatic_sorting_station
session=real2sim/sessions/automatic_sorting_station
revision="$session/cad_revision_next"
PYTHONPATH=outputs/setup/station_v4/ocp .venv/bin/python "$station/agent/import_station_step.py" \
  --step-dir '../自动分拣工作站实验场景/分拣工作站STEP图' --output "$session/v4_step_assets_next"
.venv/bin/python "$station/agent/build_v4_station.py" \
  --previous "$session/photo_revision_03" --cad "$session/v4_step_assets_next" \
  --references "$session/references" --output "$revision"
real2sim/envs/isaac51/bin/python "$station/agent/verify_v4_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" \
  --source-image "$session/references/v4/images/03_wrist_observation.png" --output "$revision/verification"
real2sim/envs/isaac51/bin/python "$station/agent/scan_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" --demo "$revision/scanner_check"
```

## V4 gripper registration to the wrist image

`cad_revision_05` fits the STEP fingers to the visible tips and ten horizontal contour slices in observation 1. A common rigid translation of both fingers and a near-closed opening reproduce the position, perspective width, and visible seam. The fit uses the V4 D435 intrinsics and hand-eye transform. The three-dimensional registration also drives the collision meshes attached to the two moving fingers. [Refined scene](real2sim/sessions/automatic_sorting_station/cad_revision_05/automatic_sorting_station.usdz) [Image landmarks](real2sim/configs/automatic_sorting_station/v4_gripper_observation.json) [Fit measurements](real2sim/sessions/automatic_sorting_station/cad_revision_05/gripper_registration.json)

The survey opening and mounting offsets are image estimates. The F6 image supplies a secondary tip check at a nominal 40 mm opening. Calibrating hardware jaw zero and contacted tube position requires physical measurements. [Full wrist comparison](real2sim/sessions/automatic_sorting_station/cad_revision_05/verification/wrist_comparison.png) [Finger detail](real2sim/sessions/automatic_sorting_station/cad_revision_05/verification/gripper_closeup.png)

Rebuild from the archived V4 geometry with the recorded wrist image and the landmark file.

```bash
station=real2sim/configs/automatic_sorting_station
session=real2sim/sessions/automatic_sorting_station
reference="$session/references/v4/images/03_wrist_observation.png"
revision="$session/gripper_revision_next"
.venv/bin/python "$station/agent/refine_v4_gripper.py" \
  --base "$session/cad_revision_04" --reference-image "$reference" --output "$revision"
real2sim/envs/isaac51/bin/python "$station/agent/verify_v4_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" --source-image "$reference" --output "$revision/verification"
```

## EW-3200 scanner

`cad_revision_06` uses the supplied EW-3200 data sheet for the scanner camera and light sources. `ReadingView` captures 640 × 480 RGB frames with an authored 36° horizontal and 27° vertical field of view. The gun includes a white illuminator, a red aimer, and the U-shaped stand from the workstation photographs. The housing and stand dimensions are visual estimates from the images. The original product specifications and the source document hash accompany the scene. [Scene](real2sim/sessions/automatic_sorting_station/cad_revision_06/automatic_sorting_station.usdz) [Scanner view](real2sim/sessions/automatic_sorting_station/cad_revision_06/verification/scannerdetail.png) [Specification](real2sim/sessions/automatic_sorting_station/cad_revision_06/scanner_specification.json)

The vial label has a 0.228 mm module, about 9 mil. The QR decoder evaluates the original image contrast using the 20 percent threshold. It can resample a crop around the aim point when the first pass misses a small or skewed symbol. The scanner test uses rendered vial images at 50, 70 and 95 mm and verifies tilted, rotated, reversed, and out-of-view cases. The product's depth-of-field entries retain their listed symbologies and module sizes. [Scanner report](real2sim/sessions/automatic_sorting_station/cad_revision_06/scanner_check/report.json)

The live reader defaults to continuous acquisition. In the GUI, select `--mode manual` and press `T` to capture the next frame. Select `--mode auto` with an initially clear scanner view to detect a vial entering the central image area. In a control script, use `BarcodeReader(mode="manual")` and call `trigger()` before the next `read()` invocation. [Reader entry point](real2sim/configs/automatic_sorting_station/agent/scan_station.py)

```bash
station=real2sim/configs/automatic_sorting_station
session=real2sim/sessions/automatic_sorting_station
revision="$session/cad_revision_06"
real2sim/envs/isaac51/bin/python "$station/agent/scan_station.py" \
  --scene "$revision/automatic_sorting_station.usdz" --demo "$revision/scanner_demo_next"
```

The derivative can be rebuilt from the prior USDZ composition and the supplied document.

```bash
revision="$session/scanner_revision_next"
.venv/bin/python "$station/agent/refine_ew3200.py" \
  --base "$session/cad_revision_05" \
  --datasheet '../自动分拣工作站实验场景/场景信息/扫码枪参数信息.docx' --output "$revision"
```
