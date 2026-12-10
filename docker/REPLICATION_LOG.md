---
venue: IROS
year: 2020
repo: mli0603__PolygonMeshVirtualFixture
url: https://github.com/mli0603/PolygonMeshVirtualFixture
commit: 07a70b2
paper: Anatomical Mesh-Based Virtual Fixtures for Surgical Robots
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/dvrk_mesh_vf.repos, docker/run_demo.bash, docker/bench/ (mesh_vf_bench.cpp, CMakeLists.txt), docker/make_meshes.py, docker/simple_teleop_probe.py, docker/dvrk_sim_vf.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (mesh/Skull.stl, Skull To PSM transform from slicer-scene/Demo-Scene.mrml); synthetic subdivided skull / icosphere meshes up to 1.19 M triangles generated at run time
demo: "headless, CPU only: (1) simpleTeleop VF controller on the skull, 50 push-5-mm-in-and-slide trials with VF on/off; (2) per-cycle run time vs mesh size, 4.6 k to 1.19 M triangles; (3) upstream simpleTeleop binary driven over OpenIGTLink like 3D Slicer; (4) dVRK 2.2.1 console with simulated MTMR + derived PSM2 (KINEMATIC), servo_cp pushed into the skull with the mesh constraint on and off"
run_command: docker build --progress=plain -t osrr/mli0603__polygonmeshvirtualfixture:demo . && docker run --rm --cpus=3 --name osrr_meshvf -e ROS_DOMAIN_ID=300 osrr/mli0603__polygonmeshvirtualfixture:demo
result: success
result_detail: "dVRK sim PSM2: 0/5 trials penetrate with the mesh VF (max 0.001 mm) vs 5/5 without it (up to 0.94 mm, through the bone). simpleTeleop over IGTL: the tip stops on the skull, max 0.0004 mm inside. Bench, skull: 46/50 trials stay outside; 4 leak during the tangential slide (max 0.98 mm) vs 50/50 without VF. Run time: 80 kHz at 4.6 k, 4.6 kHz at 74 k, 866 Hz at 298 k, 137 Hz at 1.19 M triangles (paper: 7.73 kHz at 52 k, 180 Hz at 989 k). Leaks grow on finer meshes (sweep 19/90; icosphere 328 k: 7/10). RESULT: PASS"
fixes: dependencies pinned to the dVRK 2.2.1 release set (the rosinstall's devel branches have moved; HEAD code needs the 2.2 API); OpenIGTLink built from the 2020-09 master (3.1), because the v3.0 tag has no version file and find_package(OpenIGTLink 3) rejects it; libglib2.0-dev added for sawIntuitiveResearchKit's gattlib; simpleTeleop's ROS servo_cp input never spins, so goals and the Skull To PSM transform are sent over OpenIGTLink with pyigtl; dVRK measured_cp only appears after power_on and home over ROS; ROS master on port 11600
image_size: 3.63 GB
build_minutes: 9
work_minutes: 85
date: "2026-12-06"
---

## Summary

The paper turns an STL polygon mesh into a forbidden-region virtual fixture. At every control cycle, a PD-tree finds the triangles near the tool tip. The local convexity or concavity of those triangles decides which triangle planes become linear inequality constraints. A constrained least-squares problem then gives the next joint increment: follow the teleoperation goal, subject to joint-increment limits and the mesh constraints. The core is in jhu-cisst (`cisstMesh`, `sawConstraintController::mtsVFMesh`). This repo adds `simpleTeleop`, a 6-DOF point robot, and derived dVRK components (PSM, teleop, ROS and IGTL bridges).

The image builds the whole stack: ROS Noetic, cisst/SAW, dVRK 2.2.1 and OpenIGTLink. It then runs four headless checks, without RViz or 3D Slicer:

1. **Skull benchmark:** the paper's controller, set up exactly as in `simple_teleop.cpp`.
2. **Run-time sweep:** time per control cycle against mesh size, to compare with paper Fig. 7.
3. **Upstream `simpleTeleop`:** the unmodified binary, driven over OpenIGTLink the way 3D Slicer does it.
4. **dVRK simulation:** the upstream console with the simulated MTMR and the derived PSM2, using the repo's own `console-MTMR_KIN_SIMULATED-PSM2Derived_KIN_SIMULATED-TeleopDerived.json`.

Main findings:

- **The fixture works:**
  - On the dVRK simulated PSM2, the tip never goes more than 0.001 mm into the skull, while the same commands without the constraint go through the bone.
  - `simpleTeleop` stops on the skull surface even with a goal 20 mm inside it.
- **Run time matches the paper in order of magnitude and trend:** above 1 kHz up to about 250 k triangles (the paper says about 200 k), and 137 Hz at 1.19 M triangles (paper: 180 Hz at 989 k, on an i7-8700).
- **Discrepancy:** in my scripted stress test the tip slides tangentially while it is pushed 5 mm into the surface. In 8% of the skull trials, and more often on finer meshes, it slips through the surface. In the traced cases this happened during the slide, with about 160 constraints active and the solver reporting OK. The paper does not test this case explicitly. It reports that the algorithm "is successful at providing the virtual forbidden area for all the mesh objects".

## Repository

- `simulation/`: `simpleTeleop` (catkin executable). A 6-DOF point robot with identity Jacobian and a 20 ms period. Commands arrive over ROS `/simple_robot/servo_cp` or OpenIGTLink POINT `servo_cp` (port 18944). The skull is registered with the IGTL TRANSFORM "Skull To PSM".
- `code/`, `include/`: `libdvrk_mesh_vf`, loaded by `dvrk_console_json` through `share/console-*.json`. `mtsDerivedIntuitiveResearchKitPSM` replaces `control_servo_cp` with the constrained solve once `/Transform/skull_to_psm` (ROS) or the IGTL transform has been received.
- `mesh/Skull.stl`: 4652 triangles, closed (every edge is shared by exactly 2 faces).
- `slicer-scene/`: the 3D Slicer scene with the Skull To PSM matrix.
- `scripts/`: user-study helpers (pandas, PyQt), not used here.
- Build: `scripts/dvrk_mesh_vf.rosintall` lists `devel` branches of about 12 jhu repos. HEAD (June 2023, "bump dvrk version to 2.1") uses the dVRK 2.2 API.

No upstream Dockerfile. No GPU code; everything runs on the CPU.

## Steps

1. **Pinning the dependencies.**
   - Upstream HEAD uses `m_pid_new_goal`, `get_robot_data()` and `servo_jp_internal(jp, jv)`. sawIntuitiveResearchKit 2.1.0 still has `m_new_pid_goal`; 2.2.x has the new names.
   - So everything is pinned to the dVRK 2.2.1 release set of 2023-12-29 (`docker/dvrk_mesh_vf.repos`): cisstNetlib 3.2.0, cisst 1.2.1, cisst-ros 2.2.0, crtk_msgs 1.1.0, sawIntuitiveResearchKit 2.2.1, sawRobotIO1394 2.2.1, sawControllers 2.1.0, sawTextToSpeech/sawKeyboard 1.4.0, sawOpenIGTLink 1.3.0, dvrk-ros 2.2.1.
   - sawConstraintController has no release containing `mtsVFMesh`, so it is pinned to commit 1e20319 (2023-11-25, "Updated cisst version requirement for latest release (1.2)").
   - The dvrk_video, dvrk_hrsv_widget and dvrk_matlab packages and the sawConstraintController examples are skipped with `CATKIN_IGNORE`.
2. **Build 1 failed:** sawIntuitiveResearchKit's bundled gattlib needs glib: `None of the required 'glib-2.0' found`. Fix: add `libglib2.0-dev pkg-config`.
3. **Build 2 failed:** OpenIGTLink v3.0 was not found. It installs to `lib/igtl/cmake/igtl-3.0`, and the upstream CMake hints only `igtl-3.1`. sawOpenIGTLink was silently skipped ("requires OpenIGTLink"), then `dvrk_mesh_vf` failed with `include called with wrong number of arguments` (empty `OpenIGTLink_USE_FILE`).
   - First fix: install the package config to `lib/cmake/OpenIGTLink`. Still rejected: `version: unknown`, because the v3.0 tag has no ConfigVersion file.
   - Final fix: OpenIGTLink master at a575af0 (2020-09-25, version 3.1, merged by the dVRK maintainer), plus an `ld.so.conf` entry.
   - After that, `dvrk_mesh_vf` (library and `simpleTeleop`) built with no source changes.
4. **Benchmark binary (`docker/bench/mesh_vf_bench.cpp`).** It is built against the same cisst/sawConstraintController and copies `simpleTeleop::setupVF()`: follow objective, ±0.25 mm per-step joint limits, `mtsVFMesh` with NumTrianglesInNode 5, DiagonalDistanceOfNode 5 mm, BoundingDistance 5 mm, and `msh3Mesh(true)`. It applies the Skull To PSM transform taken from `Demo-Scene.mrml`.
   - Each trial: pick a random face and start 3 mm outside it (start checked to be in free space). Command a goal 5 mm behind the face for 60 cycles, then slide that goal 20 mm along a random tangent over 160 cycles.
   - Penetration is checked independently of the controller: an inside/outside parity test on a ray through the closed mesh, with depth = distance to the mesh.
   - My first metric counted segment/triangle crossings. It was wrong: a tip riding on the surface produces spurious crossings at shared edges. Replaced by the ray-parity test, with a 0.01 mm tolerance for riding on the surface. The tip typically sits 0.0004-0.001 mm under the plane, which matches the 1 µm resolution of `msh3Mesh`.
5. **Upstream `simpleTeleop`.** I first drove it over ROS `/simple_robot/servo_cp`, but the robot never moved. `main_teleop.cpp` creates the subscriber bridge without spin and has `ros::spin()` commented out, so ROS input is dead code (publishing `measured_cp` works).
   - I switched to what the README actually does: an OpenIGTLink client (`pyigtl` 0.3.4) acting as 3D Slicer. It sends TRANSFORM "Skull To PSM" and POINT `servo_cp`.
   - `simpleTeleop` waits for `q` on stdin, so it is fed from a FIFO.
6. **dVRK.** `dvrk_console_json -t -j share/console-MTMR_KIN_SIMULATED-PSM2Derived_KIN_SIMULATED-TeleopDerived.json` loads the derived PSM/teleop/bridges and builds the mesh.
   - `/PSM2/measured_cp` is only published after `/console/power_on` and `/console/home`. The script waits for `/PSM2/operating_state` ENABLED+homed.
   - It then publishes `/PSM2/set_simulation true` and `/Transform/skull_to_psm` (the same matrix, in metres; this enables the constrained motion), and streams `/PSM2/servo_cp` goals at 100 Hz.
   - The other path, through MTM teleoperation (README: move MTMR joint 2 from 20 to 10), was not scripted. Sending PSM servo_cp exercises the same `control_servo_cp` constrained solve.
   - One debugging run failed because `/opt/ros/noetic/setup.bash` had already set `ROS_MASTER_URI` to 11311. The script now always exports port 11600.
7. **Full run:** `[demo] RESULT: PASS` in 9 min 41 s with `--cpus=3`. The benchmark is single-threaded (about 100% of one core). Host load average was 21.0 / 18.6 / 15.9 at the start and 7.5 / 9.1 / 12.3 at the end.

## Result

Full `docker run` output, condensed. Host load (`uptime`): 20.98 at the start, 7.47 at the end.

```
[demo] skull VF on : trials with penetration > 0.01 mm: 4/50, max depth 0.98374 mm, mean cycle 12.5 us (80024 Hz), active constraints mean 6.37 max 20
[demo] skull VF off: trials with penetration > 0.01 mm: 50/50, max depth 1.02554 mm
[demo] === run time vs number of triangles (paper Fig. 7: 7.73 kHz @ 51,978 -> 180 Hz @ 989,376 tri.) ===
[demo] mesh              triangles   vertices cycle_mean_us cycle_p99_us   freq_Hz  pen.tri  max_mm
[demo] Skull                  4652       2316          10.8         19.2     92890     1/10   0.347
[demo] skull_sub1            18608       9294          37.7         59.3     26503     1/10   0.912
[demo] skull_sub2            74432      37206         217.7        314.8      4593     2/10   0.291
[demo] skull_sub3           297728     148854        1155.2       2190.9       866     5/10   0.999
[demo] skull_sub4          1190912     595446        7298.6      25004.4       137     1/10   0.981
[demo] sphere_5120            5120       2562          13.7         18.4     73238     0/10   0.001
[demo] sphere_20480          20480      10242          45.2         61.1     22122     0/10   0.001
[demo] sphere_81920          81920      40962         408.5        641.5      2448     2/10   4.624
[demo] sphere_327680        327680     163842        1924.0       2991.3       520     7/10   5.000
[demo] sweep: 9 meshes, trials with penetration > 0.01 mm: 19/90, solver failures: 0
[teleop] OpenIGTLink connected: True
TELEOP {"goal_depth_mm": 5.0, ..., "max_penetration_mm": 0.0004, "final_dist_to_surface_mm": 0.0004, "final_dist_to_goal_mm": 4.859}
TELEOP {"goal_depth_mm": 20.0, ..., "max_penetration_mm": 0.0004, "final_dist_to_surface_mm": 0.0004, "final_dist_to_goal_mm": 19.206}
TELEOP_SUMMARY {"probes": 2, "ok": true}
[dvrk] PSM2 homed, tip at [ 0.2    -0.0568  0.0983] m (frame ECM)
DVRK {"mode": "vf_on", "face": 241, ..., "max_penetration_mm": 0.001, "final_dist_to_goal_mm": 6.93}
...
DVRK {"mode": "vf_off", "face": 885, ..., "max_penetration_mm": 0.94, "final_height_above_face_plane_mm": -4.999, "final_dist_to_goal_mm": 0.001}
DVRK_SUMMARY {"trials": 5, "vf_on_trials_penetrated": 0, "vf_on_max_penetration_mm": 0.001, "vf_off_trials_penetrated": 5, "vf_off_max_penetration_mm": 0.94}
[demo] RESULT: PASS
real	9m41.385s
```

**Comparison with the paper:**

- **Run time (Sec. IV-B, Fig. 7):** the paper reports 7.73 kHz at 51,978 triangles down to 180 Hz at 989,376 triangles (Stanford bunny, i7-8700), and more than 1 kHz below about 200 k triangles.
  - Here, on a loaded shared host: 4.6 kHz at 74 k and 2.4 kHz at 82 k, 866 Hz at 298 k, 520 Hz at 328 k, and 137 Hz at 1.19 M.
  - Same order of magnitude and the same roughly linear-in-N decay.
  - The cycle time includes the PD-tree search, constraint activation, `UpdateOptimizer` and `Solve`, as in the paper.
- **Virtual fixture (Sec. IV-A):**
  - Reproduced for normal approach. All dVRK and simpleTeleop probes, and every push phase I traced, stopped on the surface: 0.0004-0.001 mm under it, about the 1 µm `msh3Mesh` resolution.
  - Without the fixture, the same commands pass through the 1-2 mm-thick bone.
- **Discrepancy:** with the goal 5 mm inside and sliding tangentially, the tip leaked through in 4/50 skull trials (max 0.98 mm, the bone half-thickness) and in 19/90 sweep trials. Leaks become more frequent on finer meshes: 7/10 on the 328 k-triangle icosphere, where the tip goes 5 mm into the solid sphere.
  - Traces (`mesh_vf_bench ... --trace`; skull trial 40, sphere_81920 trial 2): the tip rides the surface for 50-70 cycles and then sinks in, at 0.25-0.43 mm per cycle.
  - At that moment 5-9 (skull) or about 160 (sphere) mesh constraints are active, and the solver returns NMR_OK.
  - So the leak comes from which triangle planes get activated, not from the optimizer failing.
- **Not reproduced:** the user study (cutting accuracy and penetration depth on real skull phantoms with a piezo cutter) needs the dVRK hardware.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/mli0603__PolygonMeshVirtualFixture.git
cd mli0603__PolygonMeshVirtualFixture
docker build --progress=plain -t osrr/mli0603__polygonmeshvirtualfixture:demo .   # ~9 min with -j3
docker run --rm --cpus=3 --name osrr_meshvf -e ROS_DOMAIN_ID=300 osrr/mli0603__polygonmeshvirtualfixture:demo
# single parts: append  bash /ws/src/dvrk_mesh_vf/docker/run_demo.bash bench|sweep|teleop|dvrk
# options: -e SWEEP_MAX=<max triangles> -e SWEEP_TRIALS=<n> -e DVRK_TRIALS=<n> -e ROS_PORT=<master port>
# inspect one trial: docker run --rm osrr/mli0603__polygonmeshvirtualfixture:demo \
#   /ws/bench_build/mesh_vf_bench /ws/src/dvrk_mesh_vf/mesh/Skull.stl skull 50 --skull-to-psm --trace
```

The run is CPU only and needs no data download. The ROS 1 master runs inside the container on port 11600.

## Limitations / notes

- **No GUI.** 3D Slicer (4.8.1) and RViz are not used. The Slicer role (sending the "Skull To PSM" transform and the red-sphere `servo_cp` POINT) is played by `docker/simple_teleop_probe.py` over OpenIGTLink. Penetration is computed geometrically instead of being viewed.
- **dVRK input path.** The dVRK test commands PSM2 with `servo_cp` directly. It does not go through the MTMR teleoperation chain of the README (operator present, teleop enable, move MTMR joint 2), which would need emulated operator presence. The constrained solve exercised is the same `mtsDerivedIntuitiveResearchKitPSM::control_servo_cp`.
- **Synthetic meshes.** The trials and the sweep meshes are my own: midpoint-subdivided skull and icospheres in place of the paper's Stanford bunny. The sweep's leak counts come from a 10-trial stress test and are noisy.
- **Dependency versions.** The dependencies are 2023 releases (dVRK 2.2.1), the API the current upstream HEAD targets, not the 2020 versions used for the paper.
- **Timings.** They were measured with `--cpus=3` on a busy 16-core host (load 8-21) and are single-threaded, so they are pessimistic relative to the paper's dedicated i7-8700.
- **Upstream defects found, not fixed:**
  - `simpleTeleop` ignores ROS `servo_cp` (no spin).
  - The CMake hint for OpenIGTLink only covers `igtl-3.1`.
  - The README points to `scene/Demo-Scene.mrml`, but the file is in `slicer-scene/`.
