# MOAD CUI

Control and data-processing software for the **MOAD rig**: a turntable-based, multi-sensor scanner with 5 Canon DSLRs, 5 Intel RealSense depth cameras and an Arduino-driven turntable. It is used for computer vision and robotic perception research.

`MultiCamCui` is a terminal program (C++) that drives every sensor and the turntable to capture complete 360° scans. A set of Python tools then turns those scans into camera poses, downscaled image sets, metric depth for the DSLR frames, NeRF reconstructions, and ground-truth 6D pose annotations for replicated multi-object scenes.

**Links:**
- [MOAD website](https://www.robot-manipulation.org/nist-moad)  
- [MOADv2 Dataset (NIST ATB Data & Models)](https://github.com/pgavriel/MOADv2)  
- [Scene Replica MOAD](https://github.com/JohnBrann/scene_replica_moad)  
- [BOP toolkit (MOAD fork)](https://github.com/pgavriel/bop_toolkit_moad)  
- [Synth Perception (Synthetic Data Generation)](https://github.com/pgavriel/synth_perception)

> **Branches:** `main-linux` is the stable branch. New work lands on `dev-linux` first. `archive-main-windows` holds the original Windows version.

---

## Contents
- [Features](#features)
- [How it fits together](#how-it-fits-together)
- [Repository structure](#repository-structure)
- [Requirements](#requirements)
- [Quick start](#quick-start)
- [Configuration](#configuration)
- [Basic usage](#basic-usage)
- [Calibration](#calibration)
- [Output data](#output-data)
- [Terminal output and logging](#terminal-output-and-logging)
- [Tips and known limitations](#tips-and-known-limitations)
- [Documentation](#documentation)

---

## Features

**Data collection** (`MultiCamCui`)
- Synchronised capture from up to 5 DSLRs (Canon EDSDK) and 5 RealSense cameras (color, depth, point cloud) at each turntable position.
- Full scans (default 72 × 5° = 360°), custom scans, single captures, and **resume** of an interrupted scan from saved state.
- Camera control from the menu: shutter / focus, Tv, Av, ISO, white balance, drive mode, for all cameras or one at a time.
- DSLR live view, used both for setting exposure and for the scene-replication overlay.
- Cameras are named deterministically from their serial numbers, defined in `config/moad_config.json` (`cam1`–`cam5`, `rs1`–`rs5`).
- RealSense point-cloud filtering (statistical outlier removal, voxel, pass-through) and optional normals.

**Automatic post-scan processing**
- Camera settings recorded per scan (`camera_config.json`).
- NeRF-ready `transforms.json` generated from the rig calibration, with no per-scan COLMAP run.
- Frame-count check and downscaled image sets (`images/`, `images_2/`, `images_4/`, `images_8/`).
- Metric depth maps for every DSLR frame using DepthAnythingv3, conditioned on the calibrated camera poses.

**Tools** (see [TOOLS.md](TOOLS.md))
- **Scene replication:** project a planned multi-object scene onto the live camera views, arrange the real objects to match, then scan.
- **Ground-truth annotation:** per-frame 6D object poses, 2D boxes, visibility and instance masks for both DSLR and RealSense frames.
- **Dataset export:** BOP-format (pose estimation) and YOLO-format (detection) datasets.
- **NeRF reconstruction:** NerfStudio in Docker, with batch training and point-cloud export.
- **Calibration:** consolidate COLMAP + CloudCompare results into one calibration file for all DSLR and RealSense cameras.
- **Depth and media utilities:** RealSense-to-DSLR depth reprojection, depth comparison, and review videos.

---

## How it fits together

```
calibrate ─▶ scan (MultiCamCui) ─┬─▶ transforms.json ─▶ images*/ ─▶ DSLR_depth/        (automatic)
                                 ├─▶ NeRF (NerfStudio) ─▶ object models ─▶ MOADv2 / synthetic data
                                 └─▶ scene-replica annotations ─▶ BOP / YOLO datasets ─▶ benchmarking
```

| Repository | Role |
|---|---|
| **moad_cui** (this repo) | Rig control, post-processing, depth, reconstruction, annotation |
| [scene_replica_moad](https://github.com/JohnBrann/scene_replica_moad) *(submodule)* | Renders scenes onto MOAD camera views; live overlay viewer; BOP / YOLO conversion scripts |
| [clutter_metrics](https://github.com/JohnBrann/clutter_metrics) | Generates the cluttered multi-object scenes that the rig replicates |
| [MOADv2](https://github.com/pgavriel/MOADv2) | Released dataset; model post-processing (decimation, texture bake, export different mesh file formats) |
| [bop_toolkit_moad](https://github.com/pgavriel/bop_toolkit_moad) | MOAD fork of the BOP toolkit: pose evaluation, analysis and visualisation |
| [synth_perception](https://github.com/pgavriel/synth_perception) | Synthetic training data (Omniverse Replicator) from MOAD object models |

---

## Repository structure

```
moad_cui/
├── src/, include/            C++ source for MultiCamCui
├── CMakeLists.txt            Build file (expects ../EDSDK)
├── install_requirements.sh   System dependencies; builds librealsense in ../librealsense
├── config/
│   ├── moad_config.json      Runtime configuration (read and updated by the program)
│   └── CONFIG_OPTIONS.md     Reference for every config option
├── calibration/              Rig calibrations: 18mm, 55mm, 55mm_joint (DSLR + RealSense)
├── scripts/                  Python tools: transforms, downscaling, annotation, calibration, depth, media
├── tools/da3_venv/           Depth Anything 3 tooling (runs in its own virtualenv)
├── docker/ns-docker/         NerfStudio container launcher and in-container scripts
├── scene_replica_moad/       Git submodule: scene replication + dataset conversion
├── docs/                     Detailed reference docs (see Documentation)
├── TOOLS.md                  Guide to the additional tools
└── CONTROL_MENU.md           Full description of every menu and sub-menu
```

---

## Requirements

**Hardware**
- 5 × Canon EOS DSLRs (the rig uses the Rebel SL3), 5 × Intel RealSense D455, and an Arduino-controlled stepper turntable.
- Connect cameras **directly to motherboard USB ports**. Hubs and extension cables caused intermittent capture failures.
- An NVIDIA GPU, for Depth Anything 3, NerfStudio and annotation rendering.

**Software**
| Component | Notes |
|---|---|
| Ubuntu 22.04 | Development and testing platform |
| CMake ≥ 3.8, C++17 compiler | |
| [Canon EDSDK for Linux v13.19.10](https://developercommunity.usa.canon.com/s/article/How-do-I-apply-for-a-development-tool-SDK-API-Etc) | Free, but needs a Canon developer account. Extract to `../EDSDK` (must contain `Header/` and `Library/`). |
| librealsense2 | Built from source by `install_requirements.sh` |
| PCL, libudev, OpenCV | Installed by `install_requirements.sh`. The script only installs OpenCV's Python package, so also run `sudo apt install libopencv-dev` for the C++ headers. |
| nlohmann/json | Downloaded automatically by CMake (the first build needs internet access) |
| Python 3 | For the scripts: `numpy opencv-python transforms3d matplotlib pybullet pyyaml` (+ `open3d trimesh plyfile` for BOP export) |
| Docker + NVIDIA Container Toolkit | Optional: NerfStudio reconstruction |
| COLMAP, CloudCompare | Only needed to create a new calibration |

**Turntable firmware:** `stepper_control.ino`, linked from the [MOAD website](https://www.robot-manipulation.org/nist-moad). Flash it with the Arduino IDE.

---

## Quick start

**1. Lay out the workspace.** The CMake file expects the EDSDK and librealsense next to the repo:
```
moad_control/
├── EDSDK/          ← Canon EDSDK for Linux (Header/, Library/)
├── librealsense/   ← created by install_requirements.sh
└── moad_cui/       ← this repo
```

**2. Clone and install dependencies.** Unplug all cameras first, to avoid conflicts with automatic device setup.
```bash
cd moad_control
git clone -b main-linux --recurse-submodules https://github.com/pgavriel/moad_cui.git
cd moad_cui
./install_requirements.sh
sudo apt install libopencv-dev
```

**3. Configure.** Edit `config/moad_config.json`. At minimum, set `output_dir`, the camera serial numbers and the turntable serial port (see [Configuration](#configuration)).

**4. Build and run.**
```bash
cmake -S . -B build
cmake --build build
sudo ./build/MultiCamCui
```
Root permissions are needed for device access and file creation during scans.

**5. Optional: depth generation.** Set up the Depth Anything 3 environment (needed for automatic DSLR depth after each scan):
```bash
source tools/da3_venv/setup_da3_env.sh
```

---

## Configuration

All runtime settings live in `config/moad_config.json`, so most changes don't need a rebuild. Use menu option `0` to reload the file while the program is running. Every option is described in [config/CONFIG_OPTIONS.md](config/CONFIG_OPTIONS.md). The ones you'll need first:

| Key | What to set |
|---|---|
| `output_dir` | Root folder for all scan data, e.g. `~/MOAD_DATA` |
| `dslr.camera_ids.CAMERA_1…5` | The 12-digit serial number of each DSLR (on the camera's bottom label). On our rig `CAMERA_5` is directly overhead and `CAMERA_1` is closest to side-on. |
| `realsense.camera_ids.rs1…rs5` | RealSense serial numbers (printed on the camera or its box, labelled S/N) |
| `realsense.enable_collection`, `dslr.enable_collection` | Choose which sensors to capture |
| `turntable_control.serial_com_port` | The Arduino's port, usually `/dev/ttyACM0`. To find it, run `sudo dmesg \| tail` right after plugging the Arduino in. |
| `transform_generator.calibration_dir` / `calibration_mode` | Calibration folder and the calibration to use (e.g. `55mm_joint`) |
| `realsense.calibration_file` | `calibration/<name>/realsense_cam_parameters.json` |
| `degree_inc`, `num_moves` | Scan pattern (default 5° × 72) |
| `da3_depth.*` | Depth generation: run automatically after a scan, virtualenv path, model cache |
| `scene_replica.*` | Scene folder, scene config, and model library used for annotations |

> The program also writes to this file (current object, pose and scan progress), so expect it to change between runs.

---

## Basic usage

### Collecting a scan
1. Start `sudo ./build/MultiCamCui` and check the startup log: every camera should be matched to its serial number, and the turntable port should open.
2. **`4` Set Object Name.** This creates `<output_dir>/<object>/` and a pose folder. Check the pose letter shown in the menu header; use **`5` Set Pose** to change it.
3. **Set exposure.** `9 → 1` starts Live View; adjust settings in **`7` Camera Options**. Use single-shot drive mode, not silent shooting. **`9 → 2` ends Live View**, which must be done before scanning.
4. **`3` Collect Single Data** to check that images arrive where expected.
5. **`1` Full Scan.** When the scan finishes, the post-scan pipeline runs automatically and the pose letter advances for the next scan.
6. If a scan stops part-way, restart the program and use **`p` Scan from saved state**.

### Main menu

| Key | Action |
|---|---|
| `1` / `2` | Full scan / custom scan (degrees per move and number of moves entered at runtime) |
| `3` | Capture one frame from every enabled sensor |
| `4` / `5` | Set object name / set pose |
| `6` | Shutter control: half press (focus), full press, release |
| `7` | Camera options: Tv, Av, ISO, white balance, drive mode; all cameras or one |
| `8` | Turntable: manual move, set tracked position |
| `9` | Live View start / stop |
| `p` | Resume an interrupted scan |
| `0` | Reload config |
| `f` | Re-run the frame-count check and downscaling |
| `s` | Scene Replica menu: set scene, live scene setup, generate annotations |
| `d` | Generate DSLR depth for the current object/pose |
| `r` | Back / exit cleanly (shuts the sensors down) |

Every option and sub-menu is described in [CONTROL_MENU.md](CONTROL_MENU.md).

### Post-scan pipeline
After a scan with the DSLRs enabled, these steps run in order. Each can be switched on or off in the config:
1. `camera_config.json`: camera model, focal setting, ISO/Tv/Av/WB, scan time.
2. `scripts/transform_generator.py` → `transforms.json`.
3. `scripts/filecount_test.py` → checks the frame count and writes `images/`, `images_2/`, `images_4/`, `images_8/`.
4. `tools/da3_venv/run_da3_scan.py` → `DSLR_depth/` (metric depth, uint16 PNG in mm).

Any step can also be run by hand. See [TOOLS.md](TOOLS.md).  

---

## Calibration

Calibration only needs to be redone when cameras, lenses or mounts change. Ready-made calibrations are in `calibration/`. `55mm_joint` is current: it places all DSLR and RealSense cameras in one coordinate frame with a scale to metres.

Outline:
1. Capture one image from every DSLR (and RealSense color stream) of a feature-rich target.
2. Run **COLMAP** to recover camera intrinsics and poses (dense reconstruction).
3. In **CloudCompare**, align the reconstruction to the turntable frame (turntable surface at Z = 0, rotation axis = +Z). Save the alignment matrix, and measure a known distance to set the metric scale.
4. Combine everything into one calibration file:
   ```bash
   python3 scripts/create_calibration.py calibration/<new_name> <colmap_work_dir>
   ```
   This writes `cam_parameters.json` (DSLRs), `realsense_cam_parameters.json` (joint calibrations) and copies the inputs into `base_files/`.
5. Point `transform_generator.calibration_mode` and `realsense.calibration_file` at the new calibration.

📄 **Step-by-step guide:** [MOAD Calibration Procedure v3.1 (DSLR + RS)](https://docs.google.com/document/d/12v_a-Z4R8HNyu2137C7DR00k5YYgdMSC7bY065bW8-A/edit?usp=sharing) (updated July 2026).

---

## Output data

Each scan is stored as `<output_dir>/<object_or_scene>/pose-<letter>/`. One pose folder is one complete scan: a different resting orientation of an object, or a different collection of the same scene.

```
<object>/
├── object_info.json, debug_log.txt
└── pose-a/
    ├── camera_config.json, transforms.json
    ├── DSLR/            cam{1-5}_{deg:03d}_img.jpg               (360, 6000×4000)
    ├── realsense/       rs{1-5}_{deg:03d}_{color,depth}.png, _cloud.ply
    ├── images/ … images_8/   frame_00001.jpg …                    (full to ⅛ resolution)
    ├── DSLR_depth/      frame_NNNNN.png (uint16, mm) + meta.json
    ├── scene_replica/   scene file, per-frame GT poses and masks  (replicated scenes only)
    └── output/          review videos and other media
```

Frame numbers are ordered by camera: `frame_id = 1 + (cam − 1) × 72 + deg / 5`, so frames 1–72 are camera 1 at 0°–355°. Folder layouts, file formats, units and coordinate frames are covered in [docs/02_FILE_STRUCTURES.md](docs/02_FILE_STRUCTURES.md) and [docs/05_CONVENTIONS.md](docs/05_CONVENTIONS.md).

---

## Terminal output and logging

Each message is prefixed with a tag, and each tag has its own colour:

| Tag | Colour | | Tag | Colour |
|---|---|---|---|---|
| `ERROR` | red background | | `REALSENSE` | teal |
| `WARNING` | bold yellow | | `SERIAL` | orange |
| `INFO` | blue background | | `TURNTABLE` | bright blue |
| `DEBUG` | blue | | `FILESYS` | bold cyan |
| `CONFIG` | bright green | | `SAVE` | magenta |
| `CAMERA` / `CANON` | bright magenta | | `TAKE`, `END`, `THREAD` | white |

- `debug.debug_verbosity` sets how much is printed to the terminal; higher values show more detail.
- `debug.log` also writes messages to `<object>/debug_log.txt`. Info, warning and config messages are always logged.
- The tag colours are defined in `src/DebugUtils.cpp` (`tag_colors`).

---

## Tips and known limitations

- **Turn Live View off** before scanning or using the shutter menu. Scans won't start while it is running. If the program exits during Live View, start and end Live View once on the next launch.
- **Turntable:** moves are in whole degrees, and a single move must not exceed **163°**: larger values overflow the firmware's step counter. Use two moves for a half turn.
- **File ownership:** the program runs as root, so output folders are root-owned. Use `sudo chown -R $USER <folder>` before editing them as yourself. Files written by the NerfStudio container are root-owned too.
