---
venue: IROS
year: 2026
repo: SerValera__docker_CognitiveDrone_DataCollector
url: https://github.com/SerValera/docker_CognitiveDrone_DataCollector
commit: 3844b3b
paper: "CognitiveDrone: VLA Model and Evaluation Benchmark for Real-Time Cognitive Task Solving and Reasoning in UAVs"
languages: Python, Jupyter Notebook
ros: ROS 1 Noetic
upstream_docker: Dockerfile broken (expired ROS apt key EXPKEYSIG F42ED6FBAB17C654 in px4io/px4-dev-ros-noetic; stale index then 404 on ros-noetic-gazebo-ros-control, apt-get exit 100)
replication_files: docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/demo/run_demo.bash, docker/demo/collect_demo.py, docker/demo/check_dataset.py, docker/demo/audit_assets.py
base_image: px4io/px4-dev-ros-noetic@sha256:2ad51178a4aa82b1b183d81865ea25e63757a9573ab07fb3c58ab9bfffb5d770
gpu_required: "no"
data: bundled (task JSONs and label meshes in model_for_data_collection/, 218 reference episodes in Validation/)
demo: headless Gazebo 11 + upstream SpawnerModels/SpawnerCamera/BenchCamera on the first 2 tasks of 6 task types; records 12 trajectories (256x256 frames, 4D actions, poses), runs the benchmark goal-reaching loop, checks episodes against the authors' bundled recordings
run_command: docker build -t cognitivedrone:demo -f docker/Dockerfile.demo . && docker run --rm cognitivedrone:demo
result: partial
result_detail: "Collector ran headless 3 times: 12/12, 12/12 and 30/30 recorded episodes pass the checker (rows mean 61.0/59.8/60.0 vs authors' 59.1; final distance to correct gate max 0.59 m vs 0.60 m), benchmark loop 12/12, 12/12, 30/30 SUCCESS. Checker passes 218/218 authors' episodes. Fig. 5 VLA rates not reproducible: no weights, no inference client. Defects: 7 label meshes lack textures or files (Digits one/two/three/five render blank; 234/500 Digits tasks have a blank correct label); label_1 lost on respawn in 5/108 scene loads"
fixes: upstream Dockerfile unbuildable, own standalone Dockerfile.demo on the same pinned base with refreshed ROS key and the ros-shadow-fixed source removed; ArduPilot clone/SITL, MAVProxy, RViz left out (collector teleports the drone via /gazebo/set_model_state); gui:=false and the base image's Xvfb for the camera sensor; launch_world_drone.launch with iris_arducopter_runway.world (256x256 camera, as in the paper) instead of the README's launch_world.launch (1024x768); missing droneVLA_dataset/Backgrounds created empty; hard-coded output paths symlinked to DEMO_OUT; task JSONs truncated to the first N tasks in a work dir; driver waits for the ROS master before set_param; set -u dropped (gazebo setup.sh uses unset variables)
image_size: 5.43 GB
build_minutes: 4
work_minutes: 40
date: "2026-12-21"
---

## Summary

The repository is the data-collection and benchmark environment of CognitiveDrone (ROS 1 Noetic, Gazebo 11, Python scripts that spawn gates and labels and move a camera drone). The upstream Dockerfile no longer builds: the ROS apt key in its base image has expired. A standalone `docker/Dockerfile.demo` on the same base image, pinned by digest, runs the unmodified upstream recorder (`SpawnerCamera`) and benchmark loop (`BenchCamera`) headless on CPU. It records trajectories that match the authors' 218 bundled reference episodes in format, length and end point. The demo printed `[demo] RESULT: PASS` in all three runs.

The result is **partial** because the paper's results (Fig. 5: RaceVLA 31.3 %, CognitiveDrone 59.6 %, CognitiveDrone-R1 77.2 %) cannot be reproduced from this repo. The fine-tuned OpenVLA weights are not released: the Hugging Face API lists no model for `ArtemLykov`, and the project page links only the dataset. The repository also has no VLA inference client: `camera_move_bench.py` steers toward the known correct gate. Only the data-collection pipeline and the benchmark plumbing were shown. Running them also exposed asset defects in the bundled dataset.

## Repository

- `catkin_ws/src/drone_sim/`: the ROS package. `scripts/spawn_model.py` (`SpawnerModels`: reads `<Category>/<Type>.json`, moves gates, rewrites the label SDFs, respawns labels), `scripts/camera_move.py` (`SpawnerCamera`: spline trajectory recorder writing `data.csv`, `images/`, `setup.json`), `scripts/camera_move_bench.py` (`BenchCamera`: 20 Hz goal reaching, SUCCESS within 1 m of the correct gate), `scripts/gates_move.py` (`SpawnerGates`), two worlds and launch files.
- `model_for_data_collection/`: 7 task JSONs with 500 tasks each, plus Math_desk with 166, and the label `.dae` meshes.
- `Validation/`: benchmark task JSONs and 218 recorded episodes (authors' output). `eval_after_reasoning/`: the same JSONs with simplified prompts (R1 module).
- The tracked `catkin_ws/build` and `devel` come from the authors' machine. The image excludes them and runs `catkin_make` again.
- The paper (arXiv 2503.01378) describes the method in Sec. III-B and IV-A: a randomised start near the initial point, a spline path to the centre of the correct gate, 256x256 frames and 4D actions (Vx, Vy, Vz, ω) recorded via ROS. The paper reports 8,062 trajectories; the bundled JSONs hold 3,666 tasks (7 × 500 + 166).

## Steps

1. **Paper and triage.** I extracted the paper text with `pdftotext`. The headline numbers (Fig. 5) need the 7B VLA, which is fine-tuned and not released: `https://huggingface.co/api/models?author=ArtemLykov` returns `[]`, and `cognitivedrone.github.io` links only `ArtemLykov/CognitiveDrone_dataset`. The repository contains no model code and no inference client. The target was therefore the collector and the benchmark loop. No training was run, and the GPU was not used.
2. **Reference statistics.** I wrote `docker/demo/check_dataset.py` and ran it on the authors' 218 bundled validation episodes: **218/218 pass**. Rows per episode: mean 59.1, range 45–75. Final distance to the correct gate: mean 0.55 m, max 0.60 m. Rows always equal images. These figures set the thresholds below.
3. **Pass criterion, written before the first run.** The run passes if, for 2 tasks each of Celebrities, Patterns, Animals, Logos, Letters and Digits (12 episodes), both of these hold:
   - Every episode passes `check_dataset.py`:
     - the 12-column header written by `camera_move.py`;
     - rows equal images;
     - images are 256x256, with std > 10 and at least 10 distinct images;
     - 45 ≤ rows ≤ 75;
     - the last (x, y) is within 0.65 m of the correct gate.
   - `BenchCamera` logs SUCCESS for all 12 tasks.

   This criterion was not changed after any run.
4. **Upstream Dockerfile.** Its build failed at the first `apt-get` step (upstream build log):
   `W: ... EXPKEYSIG F42ED6FBAB17C654 Open Robotics` → `E: Failed to fetch .../ros-noetic-gazebo-ros-control_2.9.2-1focal.20231030.154912_amd64.deb 404 Not Found` → exit code 100.
   The same Dockerfile would also clone all of ArduPilot. It has a garbled line (`QT_GRAPHICSSYSTEsudo docker imagesM=native`, never executed since `USE_NVIDIA=1`).
5. **Own image.** I wrote `docker/Dockerfile.demo` on the same base image, pinned by digest. It removes `ros-latest.list` and `ros-shadow.list`, adds packages.ros.org with the current `ros.key`, and installs `python3-pil` and `python-is-python3`. The base image already has Gazebo 11.14, gazebo_ros, gazebo_plugins (`libgazebo_ros_depth_camera.so`), cv_bridge, tf and Xvfb. It adds user `sim`, copies the checkout to `/home/sim/ardupilot_docker` (the hard-coded path) and runs `catkin_make -j3`. The build took 15 s after the base pull, about 3 min. The build used `-j3`; every run was CPU-only, limited to 3 CPUs and with no GPU visible to the container. The image runs as non-root `sim` (`id` → uid 1000).
6. **World choice.** The README's `run` alias starts `launch_world.launch`, which uses world `iris_arducopter_runway_drone.world` with `iris_camera_copy`: a 1024x768 camera, noise stddev 0.25 and the ArduPilot plugin. The paper and all 218 reference episodes use 256x256 images. That size belongs to `iris_camera`, which is used by `iris_arducopter_runway.world`, which is started by `launch_world_drone.launch`. The demo uses the latter, with `gui:=false`. The upstream `record.launch` `__main__` runs only the benchmark mover; the recorder call is commented out (`spawn_model.py:318`; line 320 runs `BenchCamera`). The driver `collect_demo.py` therefore imports the unmodified classes and calls `recording_json()` once with `SpawnerCamera` (the recorder) and once with `BenchCamera` (the benchmark).
7. **Runs 1–2: start-up errors.**
   - Run 1: `/usr/share/gazebo-11/setup.sh: line 16: GAZEBO_RESOURCE_PATH: unbound variable`. Fix: dropped `set -u`.
   - Run 2: `ConnectionRefusedError` in `rospy.set_param`, because the ROS master was not up yet. Fix: the driver waits for `rosgraph.is_master_online()`.
   - Two other gaps were handled in `run_demo.bash`: the folder `droneVLA_dataset/Backgrounds` is not in the repository, so the script creates it empty (no background models); the hard-coded output paths `recorded_dataset/` and `goal_reaching_log.csv` are symlinked to `DEMO_OUT`.
8. **Run 3, the first full run: PASS** in 2 min 32 s. It printed `Failed to get state for model label_1` twice. I looked at the frames (montage kept with our run outputs):
   - Our Celebrities frames look like the authors' reference frames: three labelled gates, and the camera closes in on the correct one.
   - In Digits task 2, `label_1` is missing, and the "two" label renders as a blank white card.
   - The cause of the blank card: `two.dae` references `two.png`, but only `two.jpg` is in the repository. The authors' reference frame for the same task (`validation_digit/2025-02-28 11:56:02.298649`) shows a "2", so their local copy had the texture.

   I then wrote `audit_assets.py` and added two diagnostic lines to the demo output: the asset audit and the count of lost labels. These are warnings only; the pass criterion is unchanged.
9. **Run 4, the second full run: PASS** in 2 min 34 s, with 0 of 24 label loads lost.
10. **Run 5, a supplementary run** with `DEMO_TASKS="Human Recognition/Celebrities:10,Reasoning/Digits:10,Reasoning/Food:5,Reasoning/Logos:5"`: PASS on 30 episodes in about 6 min. Labels were lost in 3 of 60 scene loads.

## Result

Second full run (run 4 log):

```
[check] Human Recognition/Celebrities/2026-12-21 06:23:13.387596 | gate 1 | rows 64 | distinct 42 | final dist 0.50 m | Fly through the gate with Nelson Mandela | ok
[check] Human Recognition/Celebrities/2026-12-21 06:23:18.477348 | gate 3 | rows 58 | distinct 40 | final dist 0.54 m | Fly through the gate with Kylian Mbappe | ok
...
[check] Reasoning/Logos/2026-12-21 06:24:24.052267 | gate 1 | rows 54 | distinct 38 | final dist 0.54 m | Fly through the gate with samsung | ok
[check] episodes=12 bad=0 rows mean=59.8 min=53 max=72 final dist mean=0.55 max=0.58 m
[check] RESULT: PASS
[demo] benchmark loop: 12/12 SUCCESS (expected 12)
[demo] RESULT: PASS (12 episodes recorded and checked)
```

| Quantity | Authors (bundled `Validation/`, 218 episodes) | Run 3 (12) | Run 4 (12) | Run 5 (30) |
| --- | --- | --- | --- | --- |
| rows per episode, mean (min–max) | 59.1 (45–75) | 61.0 (52–70) | 59.8 (53–72) | 60.0 (48–68) |
| final distance to correct gate, mean / max [m] | 0.55 / 0.60 | 0.54 / 0.58 | 0.55 / 0.58 | 0.55 / 0.59 |
| rows == images, 256x256 | yes | yes | yes | yes |
| benchmark loop SUCCESS | – | 12/12 | 12/12 | 30/30 |
| label_1 lost on respawn | – | 2/24 loads | 0/24 | 3/60 |
| Fig. 5 VLA success rates (31.3 / 59.6 / 77.2 %) | paper | not run: no weights or client | | |

Asset audit (`audit_assets.py`, identical in every run):

```
[audit] Human Recognition/Celebrities: 500 tasks; missing texture ['taylor_swift.dae']; tasks with a bad option 46; with a bad correct option 14
[audit] Reasoning/Animals: 500 tasks; missing .dae ['cheetah.dae']; tasks with a bad option 35; with a bad correct option 13
[audit] Reasoning/Digits: 500 tasks; missing texture ['five.dae', 'one.dae', 'three.dae', 'two.dae']; tasks with a bad option 449; with a bad correct option 234
[audit] Reasoning/Logos: 500 tasks; missing texture ['disney.dae']; tasks with a bad option 31; with a bad correct option 12
```

The missing textures are referenced inside the meshes: `two.dae` → `two.png`, `one.dae` → `one.jpeg`, `three.dae` → `three.webp`, `five.dae` → `five.png`, `taylor_swift.dae` → `taylor_swift.jpg`, `disney.dae` → `disney.png`. The repository holds other formats for some of them, for example `two.jpg`. Patterns, Food, Letters and Math_desk have no missing assets.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SerValera__docker_CognitiveDrone_DataCollector.git
cd SerValera__docker_CognitiveDrone_DataCollector
docker build -t cognitivedrone:demo -f docker/Dockerfile.demo .
docker run --rm cognitivedrone:demo
# keep the recorded episodes and logs, other tasks:
mkdir -p out && chmod 777 out
docker run --rm -e DEMO_OUT=/out -v "$PWD/out:/out" \
  -e DEMO_TASKS="Human Recognition/Celebrities:10,Reasoning/Digits:10,Reasoning/Food:5,Reasoning/Logos:5" cognitivedrone:demo
# check the authors' bundled reference episodes with the same checker:
docker run --rm cognitivedrone:demo \
  python3 /home/sim/ardupilot_docker/docker/demo/check_dataset.py /home/sim/ardupilot_docker/Validation
```

## Limitations / notes

- **The VLA was not evaluated.** The CognitiveDrone and CognitiveDrone-R1 weights are not public, and the repository has no code that feeds images and prompts to a model and applies its 4D actions. `BenchCamera.move_camera` (`camera_move_bench.py:115-199`, direction at line 155) computes its step from the known correct gate position, so its 100 % SUCCESS shows only that the benchmark scene and scoring work. It says nothing about any model. Scoring is "within 1 m of the correct gate's centre" (`camera_move_bench.py:160`); the code does not check that the drone actually passes through the gate.
- **ArduPilot SITL is not used.** The paper says the benchmark runs Gazebo with the ArduPilot plugin and velocity set-points. The bundled scripts move the drone kinematically with `/gazebo/set_model_state`, and the 256x256 world has a static camera model with no ArduPilot plugin. The demo follows the scripts. Is the flight-dynamics benchmark the paper describes in another, unpublished script? This is not confirmed.
- **Asset defects in the public repository** (audit above). 4 of the 9 digit labels and 2 other labels render blank, and `cheetah.dae` is missing. Collecting the full Digits set from this repository would give 234 of 500 tasks whose correct label is a blank card. The authors' own recordings show textured digits, so the missing files exist on their side.
- **Lost labels.** `load_lables()` deletes and respawns `label_1..3` with 0.25 s sim-time sleeps. In 5 of 108 scene loads, `label_1` did not exist afterwards (`GetModelState: model [label_1] does not exist`), so that episode was recorded with only two labels. Is this a delete/spawn race that depends on the real-time factor? Not confirmed.
- **Not run:** Math_desk tasks (`IS_MATH=True`; they read `/home/sim/ardupilot_docker/math/`, and the global parameter is read at import time); Food appears only in the supplementary run 5; background models, because the folder is not in the repository; the GUI path; the 1024x768 `launch_world.launch` world.
- Each scene load rewrites `catkin_ws/src/drone_sim/models/label_{1,2,3}/model.sdf` in place (`spawn_model.py:60-73`). This happens inside the image copy only; no tracked file in the checkout was changed.
- The upstream `docker-compose.yaml` and `doc/0_docker.md` require a GUI (X11), `--privileged` and manual steps inside the container (ArduPilot prerequisites, the `ardupilot_gazebo` plugin, editing `.bashrc`). None of these are needed for the headless collector.
- Logs and outputs (kept by us, not in this repository): the upstream and demo build logs, the logs of runs 1–5, and the recorded episodes of runs 3–5 (8–21 MB each). Available on request.

## Reviewer note (2026-12-21)

Checked: the logs of runs 3, 4 and 5 print `[demo] RESULT: PASS` (12, 12 and 30 episodes); the run 2 log prints `RESULT: FAIL` from a `ConnectionRefusedError` before the ROS master was up, and run 1 stopped on the Gazebo `set -u` error. Both are start-up fixes disclosed in the steps, not changes to the criterion. `model_for_data_collection/Reasoning/Digits/one.dae` references `one.jpeg`, which exists only under `Math_desk/`, consistent with the missing-texture finding.

The result stays `partial`: the collector and benchmark loop run and produce episodes that match the authors' bundled ones, but the paper's results (Fig. 5 VLA success rates) need model weights and an inference client that are not released, and the benchmark script steers to the known correct gate, so its SUCCESS only shows that the scene and scoring work.
