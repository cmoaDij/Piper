# Dual Piper-X sorting station simulation

This snapshot contains the Isaac Sim 5.1 workstation code for vial transfer, barcode scanning, dual-arm box replacement, and policy collection, training, and replay. It also includes the station geometry builders and the local changes to the reconstruction backend.

## Set up the workstation code

Run the following in Bash from the root of the Piper checkout. Use a new directory for the upstream checkout.

```bash
station_source="$PWD/Simulation"
git clone https://github.com/real2worlds2real/real2worlds2real.git ../Automatic-Sorting-Station-work
cd ../Automatic-Sorting-Station-work
git checkout --detach 576cbd561ad1853ee90b9a4c331d3029ee499687
git apply "$station_source/patches/real2worlds2real.patch"
mkdir -p tasks real2sim/configs
cp -R "$station_source/tasks/automatic_sorting_station" tasks/
cp -R "$station_source/real2sim/configs/automatic_sorting_station" real2sim/configs/
cp "$station_source/LOCAL_SETUP.md" .
```

To run SAM 3D Objects reconstruction, initialize its submodule at the recorded revision and apply the corresponding patch. The reconstruction environment and model setup are described in the upstream [installation guide](https://github.com/real2worlds2real/real2worlds2real/blob/576cbd561ad1853ee90b9a4c331d3029ee499687/real2sim/docs/INSTALLATION.md).

```bash
git submodule update --init --recursive real2sim/third_party/sam-3d-objects
git -C real2sim/third_party/sam-3d-objects apply "$station_source/patches/sam-3d-objects.patch"
```

The upstream changes are distributed under the [Real2Worlds2Real license](patches/Real2Worlds2Real-LICENSE) and the [SAM license](patches/SAM-3D-Objects-LICENSE), respectively.

## Run with local scene assets

Set up a Python 3.11 environment for [Isaac Sim 5.1](https://github.com/real2worlds2real/real2worlds2real/blob/576cbd561ad1853ee90b9a4c331d3029ee499687/real2sim/docs/ISAAC_SIM_51.md). From the upstream checkout root, place the following local files under `real2sim/sessions/automatic_sorting_station/` for the default run.

- `dual_piper_revision_04/automatic_sorting_station.usda`
- `dual_piper_revision_04/v4_scene_evidence.json`
- `dual_piper_revision_03/automatic_sorting_station.usda`
- `cad_revision_06/automatic_sorting_station.usdz`

Keep these paths relative to the session directory so USD can load the referenced layers.

```bash
isaac_python=/path/to/isaac51/bin/python
OMNI_KIT_ACCEPT_EULA=YES "$isaac_python" tasks/automatic_sorting_station/run.py
```

The [station guide](tasks/automatic_sorting_station/README.md) covers additional run modes. The [local setup notes](LOCAL_SETUP.md) record the scene generation commands, their input requirements, and the original local verification paths. Supply the scene, CAD and calibration inputs, datasets, and model weights locally for the workflows that use them. Simulation runs write new reports and recordings under `outputs/automatic_sorting_station/` by default.

With `pytest` installed in the simulation Python environment, run the station tests from the checkout root.

```bash
"$isaac_python" -m pytest -q tasks/automatic_sorting_station
```
