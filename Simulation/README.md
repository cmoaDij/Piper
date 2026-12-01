# Dual Piper-X sorting station simulation

This snapshot contains the Isaac Sim 5.1 workstation code for vial transfer, barcode scanning, dual-arm box replacement, and policy collection, training, and replay. It also includes the station geometry builders and the local changes to the reconstruction backend.

## Run the included simulation

The default headless run transfers one vial from red J6 to yellow F6 using the bundled dual
Piper-X scene. Use Python 3.11 on an Isaac Sim 5.1-compatible Linux x86-64 machine with an
NVIDIA RTX GPU. [NVIDIA installation guide](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html)

```bash
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/cmoaDij/Piper.git
cd Piper/Simulation
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install 'isaacsim[all,extscache]==5.1.0' --extra-index-url https://pypi.nvidia.com
python -m pip install 'hpp-fcl==2.4.4'
python -m pip check
```

Review and accept the Omniverse license when Isaac Sim first starts. Use a fresh output
directory for each run.

```bash
python tasks/automatic_sorting_station/run.py --output outputs/first-run
```

The run succeeds when `outputs/first-run/report.json` shows `"ok": true`. Use `--gpu N` to
select an RTX device or `--gui` to watch from a desktop session. Keep the scene's directory
layout so USD can resolve its models and textures. [Editable dual Piper-X scene](real2sim/sessions/automatic_sorting_station/dual_piper_revision_04/automatic_sorting_station.usda)

Use `--scan` for the barcode cycle. The station guide covers extra dependencies and local
inputs for the advanced modes. Use your active Python interpreter in its commands.
[Station guide](tasks/automatic_sorting_station/README.md)

## Set up the reconstruction framework

Run the following from the root of the Piper checkout to develop with the pinned upstream
framework. The commands create a separate checkout with the workstation code and assets.

```bash
station_source="$PWD/Simulation"
git clone https://github.com/real2worlds2real/real2worlds2real.git ../Automatic-Sorting-Station-work
cd ../Automatic-Sorting-Station-work
git checkout --detach 576cbd561ad1853ee90b9a4c331d3029ee499687
git apply "$station_source/patches/real2worlds2real.patch"
mkdir -p tasks real2sim/configs real2sim/sessions
cp -R "$station_source/tasks/automatic_sorting_station" tasks/
cp -R "$station_source/real2sim/configs/automatic_sorting_station" real2sim/configs/
cp -R "$station_source/real2sim/sessions/automatic_sorting_station" real2sim/sessions/
cp "$station_source/LOCAL_SETUP.md" .
```

To run SAM 3D Objects reconstruction, initialize its submodule at the recorded revision and apply the corresponding patch. The reconstruction environment and model setup are described in the upstream [installation guide](https://github.com/real2worlds2real/real2worlds2real/blob/576cbd561ad1853ee90b9a4c331d3029ee499687/real2sim/docs/INSTALLATION.md).

```bash
git submodule update --init --recursive real2sim/third_party/sam-3d-objects
git -C real2sim/third_party/sam-3d-objects apply "$station_source/patches/sam-3d-objects.patch"
```

The upstream changes are distributed under the [Real2Worlds2Real license](patches/Real2Worlds2Real-LICENSE) and the [SAM license](patches/SAM-3D-Objects-LICENSE), respectively.

Supply the original CAD and calibration inputs, datasets, and model weights locally for the
workflows that use them. [Scene generation and verification](LOCAL_SETUP.md)

## Run the station tests

Run the tests with the active Python environment from `Piper/Simulation` or the prepared
upstream checkout root.

```bash
python -m pip install pytest
python -m pytest -q tasks/automatic_sorting_station
```
