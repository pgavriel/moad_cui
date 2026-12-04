# MOAD CUI — Tools

Tools that work on scans after (or around) data collection. Most can be launched from the `MultiCamCui` menu and also run by hand. Paths below are relative to the `moad_cui/` folder; `<data_root>` is the `output_dir` from `config/moad_config.json`, and a scan is named `<object>/<pose>`, e.g. `ex2_009/pose-a`.

| Tool | Location | From the menu |
|---|---|---|
| [Depth Anything 3 DSLR depth](#depth-anything-3--dslr-depth) | `tools/da3_venv/` | `d`, and automatically after each scan |
| [Scene replication and GT annotation](#scene-replication-and-ground-truth-annotation) | `scene_replica_moad/`, `scripts/replica_*.py` | `s` |
| [Dataset export (BOP, YOLO)](#dataset-export-bop-yolo) | `scene_replica_moad/dataset_scripts/` | — |
| [NeRF reconstruction (NerfStudio)](#nerf-reconstruction-nerfstudio) | `docker/ns-docker/` | — |
| [Post-scan scripts](#post-scan-scripts) | `scripts/` | automatic; `f` |
| [Calibration](#calibration) | `scripts/create_calibration.py` | — |
| [Other depth and media utilities](#other-depth-and-media-utilities) | `scripts/`, `tools/da3_venv/` | — |

---

## Depth Anything 3 — DSLR depth

The DSLRs have no depth sensor. [Depth Anything 3](https://github.com/ByteDance-Seed/Depth-Anything-3) (DA3) is a multi-view depth model whose output can be conditioned on known camera intrinsics and extrinsics. Given the rig calibration and the transforms for a scan, it produces clean, **metric** depth for every DSLR frame.

- Input: `images_4/` and `transforms.json` of a scan.
- Output: `DSLR_depth/frame_NNNNN.png` (uint16, millimetres, 0 = invalid), the same frame names as the RGB images, plus `meta.json` and `previews/`.

**Setup** (once). This creates the virtualenv (default `~/venvs/da3`):
```bash
./tools/da3_venv/setup_da3_env.sh          # set up the venv (does not activate it)
source tools/da3_venv/setup_da3_env.sh     # set up and/or activate it in the current shell
```
You don't have to activate the venv to run the scripts. `da3_venv.py` provides `ensure_venv()`, which re-runs a script with the venv's Python, so plain `python3` works.

**Run**
```bash
# Whole scan (what the menu and the post-scan pipeline call)
python3 tools/da3_venv/run_da3_scan.py --scan ex2_009/pose-a            # --resume skips frames already done

# Selected turntable positions / cameras, debugging options, point clouds
python3 tools/da3_venv/run_da3_infer.py --scan ex2_009/pose-a --positions 0 90 --cameras 1 2 3

# Side-by-side RGB / depth video for checking results
python3 tools/da3_venv/util_generate_depth_video.py --mode png \
    --depth-dir  <data_root>/ex2_009/pose-a/DSLR_depth \
    --images-dir <data_root>/ex2_009/pose-a/images_4 \
    --output-dir <data_root>/ex2_009/pose-a/output --vmin 0.55 --vmax 1.35
```
Defaults (model, processing resolution, outputs) are in `tools/da3_venv/da3_config.yaml`. Command-line flags override the config file. `inference.process_res` sets the depth resolution; GPU memory use grows roughly with its square. Use `--help` on any script for all options.

---

## Scene replication and ground-truth annotation

Uses the [scene_replica_moad](https://github.com/JohnBrann/scene_replica_moad) submodule. It renders a planned multi-object scene (generated with [clutter_metrics](https://github.com/JohnBrann/clutter_metrics)) onto the MOAD camera views, using the calibration and turntable angle instead of fiducial markers. Once the real objects match the render and the scene is scanned, the same render gives exact ground truth for every frame.

**Workflow**
1. **Set up the scene.** In `MultiCamCui`, set the object name to the scene name (`4`), choose the scene (`s → 1`), start Live View (`9 → 1`), then open the overlay (`s → 2`).
2. **Place the objects** until the real ones match the rendered overlay. Keys: A/D and W/S rotate the virtual turntable; I/K, J/L, U/O adjust the offsets; ←/→ or 1–9 change camera. Press **C** to confirm: this copies the scene file and scene config into `<pose>/scene_replica/`.
3. **Scan.** End Live View (`9 → 2`), then run a full scan (`1`).
4. **Generate annotations** with `s → 3`, or by hand:
   ```bash
   python3 scripts/replica_generate_annotations.py --data-root <data_root> \
       --object ex2_006 --pose pose-b --calib-root calibration --calibration 55mm_joint \
       --model-library <clutter_metrics>/data_collection/object_sets/experiment2-dec \
       --generate-masks
   # --debug-frames 1 137 222   writes diagnostic renders for a few frames to a separate folder
   ```
   For every DSLR frame (and every RealSense frame, if captured), this writes the 6D pose of each object in that camera's frame, its 2D boxes and visible fraction (`pose_dslr/`, `pose_realsense/`), and, with `--generate-masks`, visible instance masks (`mask_dslr/`, `mask_realsense/`).
5. **Review:**
   ```bash
   python3 scripts/replica_view_annotations.py --object ex2_006 --pose pose-b   # Space play, A/D step, Tab switch sensor
   ```

Object models must be URDF files. MOADv2 has a script that makes them from fused OBJ models. Use decimated meshes: full-density meshes make PyBullet rendering very slow.

---

## Dataset export (BOP, YOLO)

Scripts in `scene_replica_moad/dataset_scripts/`:

| Script | Output |
|---|---|
| `moad_to_bop.py` | Adds annotated scans to a [BOP-format](https://github.com/thodan/bop_toolkit/blob/master/docs/bop_datasets_format.md) dataset, one BOP scene per scan, with separate ground truth for `dslr` and `realsense`, optional DSLR depth and masks, and models converted to millimetres. Object and scene IDs persist across runs. |
| `generate_bop_gt_predictions.py` | Writes the ground truth as a "prediction" file. Evaluating it should score ≈ 1.0 on every metric, which validates the dataset and the evaluation set-up. |
| `moad_to_yolo.py` | A YOLO detection dataset per scene |

```bash
cd scene_replica_moad/dataset_scripts
python3 moad_to_bop.py --data-root <data_root> --object ex2_006 --pose pose-b \
    --calib-root ../../calibration/55mm_joint --bop-root <bop_root> \
    --model-dir <MOADv2>/data/ply_for_BOP_decimated --dslr-depth-subdir DSLR_depth --masks
```
Evaluate pose estimates on the result with [bop_toolkit_moad](https://github.com/pgavriel/bop_toolkit_moad) (`scripts/eval_moad_pose.py --sensor dslr|realsense`).

---

## NeRF reconstruction (NerfStudio)

`docker/ns-docker/nerfstudio.sh` starts the official [NerfStudio](https://docs.nerf.studio/) container with the GPU enabled and the data folder mounted at `/workspace`. The scans already contain `transforms.json` and downscaled images, so no COLMAP step is needed.

```bash
cd docker/ns-docker
./nerfstudio.sh [DATA_DIR]                                    # default: DEFAULT_WORKSPACE_DIR at the top of the script
# inside the container
/workspace/scripts/full_process.sh ex2_009/pose-a             # train nerfacto, then export a point cloud
/workspace/scripts/batch_full_process.sh obj1/pose-a obj2/pose-a
/workspace/scripts/view_folder.sh ex2_009/pose-a              # viewer on port 7007
```
Models are saved to `<pose>/nerfacto/<timestamp>/` and point clouds to `<pose>/exports/`. The image, port, shared memory size and mounts can be overridden with environment variables; see the top of `nerfstudio.sh`.

---

## Post-scan scripts

These run automatically after each scan. Re-run them by hand after changing a calibration, or to repair a scan.

```bash
# NeRF-format camera poses for every frame, from the calibration and turntable angles
python3 scripts/transform_generator.py <object> -p <data_root> --pose pose-a -d 5 -r 360 \
    -c 55mm_joint --calibration_dir calibration -f

# Check the frame count, rename to frame_NNNNN.jpg, and write images/, images_2/, images_4/, images_8/
python3 scripts/filecount_test.py --data-root <data_root> --target-scans <object>/pose-a -t 360
```
Run them in this order: transforms → downscaling → depth.

---

## Calibration

`scripts/create_calibration.py` combines a COLMAP sparse model, a CloudCompare alignment matrix (`alignment_tf.txt`) and a reference measurement (`scaling.yaml`) into `cam_parameters.json`. When the reconstruction also includes RealSense images (file names starting with `rs`), it writes `realsense_cam_parameters.json` too. The inputs are copied into `base_files/`.

```bash
python3 scripts/create_calibration.py calibration/<new_name> <colmap_work_dir>
```
See the [calibration section of the README](README.md#calibration) and the [DSLR calibration guide](https://docs.google.com/document/d/12v_a-Z4R8HNyu2137C7DR00k5YYgdMSC7bY065bW8-A/edit?usp=sharing).

---

## Other depth and media utilities

| Script | Purpose |
|---|---|
| `scripts/rs_to_dslr_depth.py` | Projects RealSense depth into each DSLR view with the joint calibration, as an alternative or cross-check for DA3 depth (`--scan-dir`, `--out-dir`) |
| `scripts/view_depth_disparity.py` | Compares DA3 and RealSense-derived depth: difference video and statistics |
| `scripts/view_depth_frames.py` | Inspects a COLMAP depth map (`.bin`) |
| `scripts/imgs_to_video.py` | Turns a folder of frames into a video |
| `scripts/orbit_video_generator.py` | Renders an orbit video of a 3D model or point cloud |
| `scripts/measure_blur.py` | Finds blurry DSLR frames |
| `scripts/align_clouds.py` | Experimental: aligns point clouds from different poses |
