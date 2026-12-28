# rc-lio-graph

**rc-lio-graph: Small-field LiDAR mapping and relocalization**

[中文 README / Chinese documentation](README.zh-CN.md) · [Latest 11-minute drive](docs/drive_20261228.md) · [V1.5 modes, recovery and validation (Chinese)](docs/v15.md)

rc-lio-graph is a ROS 2 Jazzy project for Livox MID-360 online mapping and map-based relocalization. It combines the official FAST-LIO2 frontend, an optional 15-state ESKF with a parallel fixed-lag GTSAM IMU preintegration smoother, BTC + Scan Context++ place recognition, geometric verification, and a GTSAM iSAM2 Pose3 backend. The repository also includes a keyboard-driven MuJoCo + RViz2 simulator and the RC 2027 field assets needed to reproduce the demo.

- **Default input:** MID-360 point cloud and built-in IMU. The backend can run directly from existing FAST-LIO2 output.
- **Default fusion:** External M-G365 IMU with ESKF and parallel Local Opt. The global graph uses Local Opt. Wheel odometry remains disabled.
- **Main outputs:** Local and global poses, an online map cloud, reusable map snapshots, and the `map → odom` correction.
- **Handoff guide:** [handoff/README.md](handoff/README.md).
- **Detailed field experiment:** [docs/field45.md](docs/field45.md).
- **Full Chinese documentation:** [README.zh-CN.md](README.zh-CN.md).

## Deploy on a robot

These steps cover a **MID-360 and an M-G365 with no wheel encoders**. A MID-360 alone can also run FAST-LIO2 and online mapping.

### Build and connect the sensors

On Ubuntu 24.04 x86_64 with ROS 2 Jazzy, install CMake, colcon, GTSAM 4.2 and the C++ dependencies in [Quick start](#quick-start). MuJoCo is optional for hardware deployment. Install Livox-SDK2 and the full `livox_ros_driver2` package. Set the host interface and sensor IP addresses in the driver's `MID360_config.json`. The commands assume the driver workspace is `~/ws_livox`. Substitute your installed path. See the [Livox driver build instructions](https://github.com/Livox-SDK/livox_ros_driver2#readme).

Build from the repository root in **bash**. `ros2 pkg executables` should list `livox_ros_driver2_node`. The bundled offline interface package has the same package name and provides message definitions only. Source the full driver before building the frontend.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash
ros2 pkg executables livox_ros_driver2
bash tools/build_frontend.sh
source build/frontend/install/setup.bash
cmake -S . -B build -DWITH_ROS2=ON -DWITH_RESTRICTED_DESCRIPTORS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/install"
cmake --build build -j4
cmake --install build
```

Start the MID-360 in a dedicated driver terminal. Install or adapt a separate G365 driver to publish `/mg365/imu`. Use the same `ROS_DOMAIN_ID` in all terminals.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

| Input topic | Hardware check |
| --- | --- |
| `/livox/lidar` | Use `livox_ros_driver2/msg/CustomMsg` with `timebase` and per-point `offset_time` for FAST-LIO2 deskewing. |
| `/livox/imu` | Feed the built-in IMU's `sensor_msgs/msg/Imu` to FAST-LIO2 alongside the cloud. |
| `/mg365/imu` | Publish `sensor_msgs/msg/Imu` with angular velocity in rad/s and specific force in m/s². A stationary, level vehicle should read about +9.81 m/s² along body Z after rotation. Keep gravity in the measurement and synchronize the acquisition timestamps of both devices. |
| `/wheel_states` | Keep `use_wheels: false` until three real encoders are connected and their radii, geometry and lever arm are calibrated. |

### Calibrate the mount and measurement uncertainty

Set `lio_mount_rpy_deg` (built-in IMU to chassis rotation), `imu_to_body` (row-major G365 to chassis rotation matrix) and `lio_to_external_imu_m` (displacement from the built-in IMU to the G365, in chassis axes, metres) in [config/indoor.yaml](config/indoor.yaml). The simulated `[45.0, 0.0, 90.0]` depends on the mounting axes. A 45° upward tilt alone does not determine all three angles. Run `cmake --install build` after editing and restart localization.

| Component | Hardware action |
| --- | --- |
| Simulated sensors and truth | Start the ROS launch below. Reserve `tools/drive.sh` for simulation, including synthesized scans, random return dropout, range perturbations, noise on both IMUs, fixed G365 offsets and synthetic wheel speeds. Feed live driver measurements to the robot. Leave `load_map` empty for first-time mapping and `map_from_odom_xyyaw_deg` unset when the starting pose on a saved map is unknown. |
| IMU noise models | Keep process noise, bias random walks and preintegration covariance. The built-in IMU uses `acc_cov`, `gyr_cov`, `b_acc_cov` and `b_gyr_cov` in the [FAST-LIO2 configuration](config/mid360_indoor.yaml). G365 parameters are compiled into the [ESKF](src/filter.cpp) and [Local Opt](src/local_optimizer.cpp). The node does not import covariance from the IMU messages. Record stationary data from each device for calibration. |
| Pose and graph weights | Keep LIO observation covariance, the marginal prior, ICP regularization, adaptive loop covariance and degeneracy checks. These control constraint strength. Inspect innovations and loop corrections on recorded straight runs, turns, ramps and revisits before tuning the weights. |

### Start localization, check outputs and save the map

Open a fresh **zsh** in the repository root. In bash, change all four setup script extensions to `.bash`.

```zsh
source /opt/ros/jazzy/setup.zsh
source ~/ws_livox/install/setup.zsh
source build/frontend/install/setup.zsh
source build/install/share/rc_lixvo/local_setup.zsh
ros2 launch rc_lixvo indoor.launch.py use_sim_time:=false \
  external_imu:=true global_odom_source:=local_opt save_path:="$PWD/robot.map"
```

For a MID-360 alone, replace the two fusion arguments with `external_imu:=false global_odom_source:=eskf`. In this mode `/lixvo/odom` publishes FAST-LIO2 poses in chassis axes. With a G365, `/lixvo/odom` carries the ESKF output, `/lixvo/local_opt` the local optimized pose and `/lixvo/global` the global estimate.

Start at rest. In another terminal with the same environment, run the checks individually and stop each `topic hz` with Ctrl+C. Check that each sensor topic has one hardware publisher and that FAST-LIO2 publishes `/Odometry` and `/cloud_registered_body`. After `Local ESKF initialized` appears, check the local pose, then drive slowly and record the session. Skip G365 and Local Opt topics for a MID-360-only run.

```bash
ros2 topic info /livox/lidar --verbose
ros2 topic hz /livox/imu
ros2 topic hz /mg365/imu
ros2 topic hz /lixvo/local_opt
ros2 topic echo /lixvo/frontend_health --once
ros2 topic echo /lixvo/status --once
ros2 bag record /livox/lidar /livox/imu /mg365/imu /Odometry \
  /cloud_registered_body /lixvo/odom /lixvo/local_opt /lixvo/global /lixvo/frontend_health /lixvo/status
```

After mapping, request a snapshot with `ros2 service call /lixvo/save std_srvs/srv/Trigger '{}'`. Wait for the node to print `saved` and the full path before shutdown. On the next launch, add `load_map:="$PWD/robot.map"` and choose a separate `save_path`. The published accuracy figures come from simulation. Use an independent reference trajectory to measure accuracy on the robot.

## Configurable cloud range

Cloud range is now configurable. The optional `config/range25.yaml` profile uses a 25 m backend range and distance-dependent voxel sizes of 0.07 / 0.14 / 0.28 / 0.42 m at 5 / 12 / 25 m boundaries. BTC consumes the full sampled submap. SC++ uses a 25 m extent with approximately 1 m grid spacing. Sparse ICP plane cells can gather neighboring support while keeping the existing geometric acceptance checks. ESKF and Local Opt remain available.

The small-field default retains 13 m returns and uniform sampling because the wider profile increased XY RMSE on all four replayed routes using the existing 13 m input data. Enable the wider profile with `bash tools/drive.sh --map online --lidar-range 25 --params-file config/range25.yaml`. Use `--no-range-adaptive-voxel` for a uniform-sampling comparison. Loaded maps keep their saved sampling and descriptor settings. The wider profile excludes returns beyond 25 m because the current backend has no calibrated return-quality filter.

See [the range review and validation guide](docs/range_sampling.md) for the full replay comparison. The historical accuracy tables below continue to describe their original runs.

### Startup commands for each range profile

[中文启动命令、默认不分层的原因与参数说明](README.zh-CN.md#不同距离配置的完整启动命令)

Run one command at a time from the project root. The examples explicitly use `--map online` to create a new map, run ESKF and Local Opt, feed Local Opt poses to the global graph, and leave wheel odometry disabled. The driving script loads the ROS environment itself. Append `--root "$PWD/handoff/assets"` to use the bundled simulator assets.

**Layered sampling is disabled by default.** Running `bash tools/drive.sh` without arguments selects the existing `ring` map. Keep `--map online` when comparing mapping configurations.

| Profile | Configuration | Simulated / backend range | Submap voxel size | SC++ extent and grids |
|---|---|---|---|---|
| Current small-field default | `indoor.yaml` | 13 / 13 m | Uniform 0.07 m | 12 m, PC 12×48, CC 24×24 |
| Explicit former range settings | Base + `range_legacy.yaml` | 13 / 13 m | Uniform 0.07 m | 12 m, PC 12×48, CC 24×24 |
| Wider layered profile | Base + `range25.yaml` | 25 / 25 m | 0.07 / 0.14 / 0.28 / 0.42 m | 25 m, PC 25×48, CC 50×50 |
| Wider uniform comparison | Wider profile + sampling override | 25 / 25 m | Uniform 0.07 m | 25 m, PC 25×48, CC 50×50 |

#### Default startup with uniform sampling

The shortest command already disables layered sampling.

```bash
bash tools/drive.sh --map online
```

To specify the sampling mode, range and fusion sources explicitly, use this command.

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 13 --no-range-adaptive-voxel
```

Expect `CLOUD_RANGE max_m=13.00 layered=0 sparse_planes=0` and `sc_range_m=12.00 sc_grid=12x48/24x24` in the startup log.

#### Explicit former range configuration

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 13 --params-file config/range_legacy.yaml \
  --no-range-adaptive-voxel
```

This matches the current unmodified base configuration's range and sampling settings. It restores only the range, voxel and SC++ settings. Other modules retain the current implementation and configuration.

#### Wider 25 m layered configuration

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 25 --params-file config/range25.yaml \
  --range-adaptive-voxel
```

Distance boundaries are 5 / 12 / 25 m, with 0.07 / 0.14 / 0.28 / 0.42 m voxels and a 25 m cutoff. Sparse ICP plane-neighborhood support is enabled alongside layered sampling. Expect `max_m=25.00 layered=1 sparse_planes=1` and `sc_range_m=25.00 sc_grid=25x48/50x50`. Return-quality filtering beyond 25 m remains unimplemented.

#### Wider 25 m configuration with uniform sampling

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 25 --params-file config/range25.yaml \
  --no-range-adaptive-voxel
```

This uses uniform 0.07 m voxels, disables sparse plane-neighborhood support, and retains the wider SC++ configuration. Expect `max_m=25.00 layered=0 sparse_planes=0`. Monitor `cloud_points`, `window_build` and `backend` because uniform sampling can retain more points.

#### Why the default keeps uniform sampling

With the same historical 13 m raw input data, global XY RMSE for north / south / east / west changed from **4.56 / 6.93 / 5.92 / 7.24 cm** to **5.52 / 9.16 / 7.45 / 9.19 cm** using the wider layered profile. The small-field defaults therefore remain unchanged.

The wider profile changes sampling density, SC++ scale and sparse plane support together. Each replay also restarts the frontend, and the data adds no distant hall structures. These results cannot isolate the effect of layered sampling or establish performance in a larger venue. See [the full comparison](docs/range_sampling.md).

#### ROS 2 hardware startup

After building and installing the project, source the environment for your shell. Use the matching block below.

```bash
# bash
source /opt/ros/jazzy/setup.bash
source build/frontend/install/setup.bash
source build/install/share/rc_lixvo/local_setup.bash
```

```zsh
# zsh
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
source build/install/share/rc_lixvo/local_setup.zsh
```

Configure the Livox driver and external IMU, verify timestamps and extrinsics, then select one launch command. Each starts FAST-LIO2 and the backend.

```bash
# Current default, uniform 13 m
ros2 launch rc_lixvo indoor.launch.py save_path:="$PWD/arena.map"

# Explicit former range settings, uniform 13 m
ros2 launch rc_lixvo indoor.launch.py \
  range_profile:=range_legacy.yaml save_path:="$PWD/arena_legacy.map"

# Wider layered profile
ros2 launch rc_lixvo indoor.launch.py \
  range_profile:=range25.yaml save_path:="$PWD/arena_range25.map"
```

The launch file currently exposes the profile selector. For a 25 m uniform-sampling hardware comparison, keep an existing FAST-LIO2 instance running and start the backend directly with the following command. Run only one backend instance.

```bash
build/lixvo_node --ros-args --params-file config/indoor.yaml \
  --params-file config/range25.yaml -p range_adaptive_voxel:=false \
  -p save_on_exit:=true -p save_path:="$PWD/arena_range25_uniform.map"
```

Without an M-G365, append `external_imu:=false global_odom_source:=eskf` to a launch command. For direct backend startup, append `-p use_external_imu:=false -p global_odom_source:=eskf`. The `eskf` output path then carries FAST-LIO2 poses, and Local Opt does not run.

#### Overrides and saved maps

- The driver applies the base YAML, additional `--params-file`, then explicit algorithm switches. `--lidar-range` changes simulated returns only.
- Loaded maps retain their saved range, layered sampling, plane-support and SC++ settings. `--no-range-adaptive-voxel` cannot change a loaded map's sampling policy. Use `--map online` to build a new comparison map.
- Sampling switches preserve the existing fusion and registration modules. The seven previously enabled algorithm switches keep their base settings.
- Run `cmake --install build` after editing configuration or launch files. The driving script reads workspace configuration directly.


## Current repository structure

```text
RC-LIO-Graph/
├── .vscode/                 # VS Code build and editor settings
├── build/                   # Local binaries and run outputs, Git-ignored
├── config/                  # SLAM, MID-360 and RViz2 configuration
├── docs/                    # Field experiment report, CSV files and figures
├── handoff/
│   ├── README.md            # Setup and reproduction guide
│   └── assets/              # RC 2027 field meshes and MID-360 scan pattern
├── include/lixvo/           # Core SLAM public headers
├── launch/                  # ROS 2 launch files
├── src/                     # Frontend adapter, fusion, descriptors, graph and storage
├── tests/                   # C++/Python tests and field replay tools
├── third_party/             # FAST-LIO2, BTC, Scan Context++ and Livox interfaces
├── tools/                   # Build, map export and keyboard simulator
├── CMakeLists.txt           # C++17 / ROS 2 build definition
├── package.xml              # ROS 2 package manifest
├── README.md                # English overview
├── README.zh-CN.md          # Full Chinese documentation
├── README (2).md            # Current implementation and design notes
└── THIRD_PARTY.md           # Upstream versions, licenses and local changes
```

The tracked repository contains source code, documents, tests and simulation assets. Generated `build*/` directories, `*.map` snapshots and runtime logs are excluded by `.gitignore`.

## License model

The original rc-lio-graph code, configuration, tests and documentation use the BSD-3-Clause License in [LICENSE](LICENSE). This is a mixed-license repository. Vendored or adapted third-party components keep their own licenses and are listed in [THIRD_PARTY.md](THIRD_PARTY.md).

The navigation default builds BTC and Scan Context++ so it matches the current tested pipeline. BTC has no identified upstream license in the pinned tree, and the Scan Context++ adaptation is CC BY-NC-SA 4.0. Preserve the notices and obtain the required permissions before redistributing or commercializing a build that includes them. A legacy-only build is available with `-DWITH_RESTRICTED_DESCRIPTORS=OFF`.

## Latest simulation result

**2026-12-28 — 11-minute empty-map drive with ESKF, Local Opt and global iSAM2, without wheel odometry**

Run `build/drive/20261228_200824_724558/run_01_east`. The final telemetry timestamp is **673.295 s** and the mapping log reports **893.39 m** of travel. The saved full graph has **1,657 nodes, 2,654 factors and 159 accepted loop closures**, including 838 local ICP edges. Forty-two loops received weak-support covariance adjustments and four triggered long-baseline protection; two triggered both. The backend median / P95 / peak window time was **9.07 / 66.23 / 136.96 ms**. Full and stable map snapshots were saved after the stable-map heuristic reached `revisits=2/2 ready=1`.

![Horizontal error and recovery from five IMU interruptions](docs/drive_20261228.png)

The tables use every valid sample from each output against MuJoCo ground truth. XY is horizontal Euclidean error; height and yaw use absolute errors. Local Opt publishes at the approximately 10 Hz LIO measurement times, while the recorded ESKF and Global streams have a 5 ms median period. Their sample counts and valid intervals therefore differ.

| Output | Samples | XY mean | XY median | XY RMSE | XY P95 | XY peak |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 134,020 | 5.14 cm | 5.10 cm | 5.64 cm | 8.85 cm | 14.73 cm |
| Local Opt | 6,694 | 5.05 cm | 5.01 cm | 5.53 cm | 8.63 cm | 14.56 cm |
| Global iSAM2 | 129,200 | **3.94 cm** | **3.72 cm** | **4.45 cm** | **7.72 cm** | 14.52 cm |

| Output | Height mean | Height median | Height RMSE | Yaw mean | Yaw median | Yaw RMSE |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 1.49 cm | 1.41 cm | 1.73 cm | **0.115°** | **0.078°** | **0.161°** |
| Local Opt | 1.48 cm | 1.41 cm | 1.72 cm | **0.114°** | **0.078°** | **0.160°** |
| Global iSAM2 | **1.15 cm** | **1.07 cm** | **1.39 cm** | 0.185° | 0.162° | 0.227° |

Across 129,200 shared ESKF/Global timestamps from 1.400–673.295 s, global optimization reduces XY RMSE from **5.63 to 4.45 cm**, XY P95 from **8.81 to 7.72 cm**, and height RMSE from **1.73 to 1.39 cm**. Its yaw RMSE is higher: **0.227° versus 0.160°**. This run's Global XY RMSE, XY P95 and yaw RMSE are below the V1.5 planning reference values of 5 cm, 8 cm and 0.3°.

Five IMU interruptions triggered ESKF reinitialization. All five recovered; controller-observed times from LOST to local/global valid were **1.89–7.58 s / 2.85–8.47 s**. The status stream reports 96.64% local-valid and 93.11% global-valid messages, including startup and recovery. Global's longest recorded output interval was **2.405 s**.

See the [full run report](docs/drive_20261228.md), [machine-readable metrics](docs/drive_20261228.json) and [V1.5 validation](docs/v15.md). The original CSV, SVG, snapshots and ROS logs remain in the Git-ignored local run directory. These are simulation results; the approximately 11.2-minute run does not replace the 60-minute soak or on-robot acceptance tests. Run `ctest --test-dir build --output-on-failure` to check the code and drive model.

## Quick start

The verified environment is Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, GTSAM 4.2, PCL, Eigen3, TBB and Boost.Serialization. See the [handoff guide](handoff/README.md) for full dependencies and simulator instructions.

```sh
git clone https://github.com/MTFTau-5/RC-LIO-Graph.git
cd RC-LIO-Graph
source /opt/ros/jazzy/setup.bash
python3 -m pip install mujoco glfw numpy
bash tools/build_frontend.sh
cmake -S . -B build -DWITH_ROS2=ON -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
cmake --install build
source build/frontend/install/setup.bash
source build/install/share/rc_lixvo/local_setup.bash
ctest --test-dir build --output-on-failure
```

Start keyboard simulation from an empty map:

```sh
bash tools/drive.sh --root "$PWD/handoff/assets" --map online --fusion eskf
```

Load a saved graph snapshot and relocalize:

```sh
bash tools/drive.sh --map "$PWD/build/drive/20261222_195406_018516/run_02_east.map" --start east
bash tools/drive.sh --check-relocalization \
  --map "$PWD/build/drive/20261222_195406_018516/run_02_east.map" \
  --start east --fusion eskf --global-odom local_opt
```

Snapshots named `run_XX_<zone>.map` provide their recording zone automatically. Use `--map-start <zone>` for renamed snapshots. `--blind` omits the coarse odometry prior. The automated check verifies a cross-session loop and reports global trajectory errors. The saved `run_02_east.map` passed from the same east spawn with global output at 2.30 s, 3.7 cm XY RMSE, 5.5 cm maximum XY error, 0.33° maximum yaw error and 1.4 cm maximum height error. The aligned graph is saved per run and does not replace the input snapshot.

The yellow MuJoCo heading arrow is display-only ground truth. Its pose now updates at each 5 ms simulation step while a LiDAR sweep is being generated, instead of waiting for the full sweep and then interpolating behind it.

Run `bash tools/drive.sh --root "$PWD/handoff/assets" --check-contact` for a headless braking and turning test near the fence. It starts with an empty map, uses the simulated G365 without wheel encoders, and feeds Local Opt poses to the global graph. All three outputs must stay within 0.30 m of the simulated XY position. The CSV, SVG and graph snapshot are saved under `build/drive/`.

After changing the vendored FAST-LIO2 sources, rebuild with `bash tools/build_frontend.sh`. The indoor profile limits the fifth plane neighbour to 0.30 m for a 0.15 m map voxel. After a scan dropout, IMU propagation continues until a scan has at least 50 downsampled points. Check these settings on recorded sensor data before switching environments.

When a run ends or you press `R` to start another run, the driver writes an SVG beside that run's CSV. It overlays ground truth, local odometry, global optimization and `local_opt` when available, with XY, yaw and height error plots. To compare the global graph driven by the fixed-lag smoother, use `--fusion eskf --global-odom local_opt`. ESKF remains available in `/lixvo/odom`, while the global graph consumes Local Opt poses.

Start with a configured Livox ROS 2 driver:

```sh
ros2 launch rc_lixvo indoor.launch.py save_path:="$PWD/arena.map"
```

## Optional registration and monitoring

Run `bash tools/drive.sh --map online` to use the default ESKF fusion and Local Opt graph input. For FAST-LIO2 output without external IMU fusion, use `--fusion lio`. This automatically selects the `eskf` output path, which carries FAST-LIO2 poses in that mode.

The driving simulator enables the algorithm switches in `config/indoor.yaml`. Each can be overridden independently at startup. This example starts without a map or wheel encoders. ESKF and Local Opt both publish, and the graph consumes Local Opt poses.

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --local-icp-regularization --btc-coarse-registration --frontend-health \
  --btc-adaptive-corners --btc-post-icp-inliers \
  --loop-adaptive-covariance --loop-long-baseline-guard
```

| Driver switch | ROS 2 parameter | Effect |
|---|---|---|
| `--local-icp-regularization` | `local_icp_regularization` | Uses `D(C + I)D` for new local ICP edges during online mapping. `C` is the normalized covariance and `D` contains the original standard deviations. Cross terms are preserved. Reloading snapshots leaves stored edges unchanged. |
| `--btc-coarse-registration` | `btc_coarse_registration` | Retries failed registrations using gravity-leveled BTC corner pairs to estimate yaw and translation independently. Retains spatial retrieval, reciprocal ICP, motion and heading gates, two-window confirmation and deduplication. Blind starts use the original pipeline until an alignment exists. Requires BTC features. |
| `--btc-coarse-mapping` / `--btc-coarse-query` | `btc_coarse_mapping` / `btc_coarse_query` | Enable corner-pair recovery separately for new and loaded maps. Both default to on and require `btc_coarse_registration`. |
| `--btc-coarse-mapping-agreement-m` | `btc_coarse_mapping_agreement_m` | If either window uses corner-pair recovery while mapping, the indoor profile requires the two odometry-compensated translations to agree within 0.07 m. Loaded maps and ordinary pairs retain 0.25 m. |
| `--loop-support-scale` / `--loop-direction-scale` | `loop_support_scale` / `loop_direction_scale` | Multipliers for the support and direction variance additions on new loops. Both default to 1 and accept 0–100. See the [three-batch evaluation](docs/ablation13/tuning/README.md). |
| `--btc-adaptive-corners` | `btc_adaptive_corners` | Keeps strong native BTC corners. Below `min(24, keys)`, adds maxima from a horizontal projection through the sensor, then weaker native plane maxima. Enforces `btc_nms_m` spacing on additions. |
| `--btc-post-icp-inliers` | `btc_post_icp_inliers` | Recounts one-to-one corner matches at both final ICP poses. The smaller inlier fraction contributes a bounded ranking bonus when both directions have distributed support. Prior-only starts retain strict geometry gates. |
| `--loop-adaptive-covariance` | `loop_adaptive_covariance` | Reduces horizontal and yaw weight for new loops with weak reciprocal BTC support. Skipped with legacy features. |
| `--loop-long-baseline-guard` | `loop_long_baseline_guard` | Reduces cross-baseline translation and yaw weight when horizontal separation exceeds 2 m and absolute yaw–lateral correlation exceeds 0.90. |
| `--frontend-health` | `frontend_health` | Publishes `diagnostic_msgs/msg/DiagnosticArray` on `/lixvo/frontend_health` at 5 Hz and on tracking transitions. Reports timing, rejected updates, pre-correction ESKF innovations and window geometry, independently of the always-on localization safety checks. |

Use `--no-btc-adaptive-corners --no-btc-post-icp-inliers` to restore the original extraction and scoring. The ROS 2 launch file also enables the algorithm switches, external IMU fusion and Local Opt graph input by default. To inspect the simulator from a ROS 2 shell, use `ROS_DOMAIN_ID="${LIXVO_SIM_DOMAIN:-117}" ros2 topic echo /lixvo/frontend_health`.

The default strong threshold is six occupied bins. Reserves may use up to two fewer bins, down to four. Thresholds already at or below four stay unchanged. The 50-bit descriptors and default caps of 80 corners and 240 triangles are unchanged. Loading an existing map preserves historical descriptors and track indices. Only live windows get new corners until the map is rebuilt. `key_corners` and `key_triangles` report the new keyframe counts or `-1` when no keyframe was added.

`LOOP_SUCCESS` reports forward/reverse `seed_inliers` and `btc_post` counts. `btc_post=-1/-1` means recounting is disabled. Final matches require distance below 18 cm and Dice ≥ `min_dice` (default 0.60). `btc_distributed=1` requires both directions to have at least four pairs, at least 12% of the smaller set, and adequate spread along two axes in both frames. These matches depend on the ICP solution and cannot establish independent BTC localization. `keys` and `triangles` show historical/current counts.

For a baseline with unchanged loop weights, append `--no-loop-adaptive-covariance --no-loop-long-baseline-guard` to the driving command. To enable both adjustments through ROS 2, run

```bash
ros2 launch rc_lixvo indoor.launch.py external_imu:=true global_odom_source:=local_opt \
  local_icp_regularization:=true btc_coarse_registration:=true frontend_health:=true \
  loop_adaptive_covariance:=true loop_long_baseline_guard:=true
```

Only new loops that pass confirmation and deduplication receive covariance adjustments. Gravity from query odometry defines the horizontal plane in the query Pose3 tangent frame. The adjustment preserves rotation–translation cross terms and the marginal variances of height, roll and pitch. Optimization can still change those estimates. Snapshots store the adjusted matrix once, including across graph rebuilds.

- `support_var_add` is the normalized variance added to horizontal translation and yaw. When reciprocal support fails the spread test, it equals `2 − min(n, 4) / 4` for the smaller final inlier count `n`. Distributed matches keep their original weight. With recounting disabled, only `0/0` seed counts trigger an addition of 1.
- `baseline_xy_m` measures horizontal separation. `yaw_lateral_corr` comes from the original ICP covariance. `direction_var_add` adds `3 × clamp((distance − 2) / 2) × clamp((abs(correlation) − 0.90) / 0.10)` to lateral translation and yaw, with both clamps bounded to `[0, 1]`. Along-baseline translation receives no directional penalty. Both additions accumulate on yaw. `sigma_xyz` and `sigma_rot` still report nominal scales. Validate these indoor simulation thresholds on hardware.

`FRONTEND_HEALTH` logs tracking transitions. Three consecutive faults or one second without updates trigger `LOST`. Five healthy updates clear the warning. Geometry warnings are independent of tracking. Pausing the simulator can trigger a timeout. `BTC_COARSE` reports attempts, generated seeds, proposals and confirmations. `confirmed=1` means at least one of the two windows used recovery. Count accepted loops using `LOOP_SUCCESS`.

Run `build/lixvo_coarse_replay survey.map [more.map ...] > build/btc_replay.csv` to compare recovery on single-session BTC snapshots. The tool reconstructs the eligible map prefix without vocabulary votes, offsets the initial pose by 1 m along X and 10° in yaw, and tries two non-overlapping windows within four seconds. Errors measure agreement with previously accepted loops. This selected sample cannot establish field accuracy or false-positive rates.

## Architecture

```text
MID-360 point cloud + built-in IMU
                    ↓
          Official FAST-LIO2 frontend
                    ↓
     Deskewed cloud + local odometry
            ├── FAST-LIO2 pose + optional M-G365 IMU
            │                  ↓
            │         15-state ESKF → /lixvo/odom
            │                  ├── Local ICP and BTC + SC++ loop verification
            │                  │                  ↓
            │                  │           GTSAM iSAM2 global graph
            │                  └── 2 s IMU preintegration + Schur marginalization
            │                                     ↓
            │                             /lixvo/local_opt
            └─────────────────────────────────────┘
                                  ↓
                       Global pose + map cloud
```

## Documentation and validation scope

- [Long-run simulation report](docs/drive_20261228.md): 893.39 m mapping, accuracy, five IMU recoveries and reproducible metrics.
- [Chinese README](README.zh-CN.md): complete build, runtime, interface, parameter and testing documentation.
- [Handoff guide](handoff/README.md): clean setup, keyboard controls, snapshots and reproduction commands.
- [MID-360 45° field experiment](docs/field45.md): mapping and relocalization routes, error tables and reproducibility details.
- [Implementation and design notes](README%20%282%29.md) and [third-party notices](THIRD_PARTY.md).

Current results cover synthetic replay, local ROS 2 message tests and simulation. Robot rosbags, sensor extrinsic calibration, chassis geometry, hardware ground truth and latency on the target 7840HS platform still require on-robot validation.

`/lixvo/status` publishes localization health at about 20 Hz. Require fresh `local_valid` for motion and `global_valid` for map goals. The simulator scales motion on degradation and brakes on local loss or heartbeat timeout. The robot controller must implement its own watchdog and independent stop.

Use `enable_local_optimizer:=false global_odom_source:=eskf` to disable smoothing. With external IMU fusion and smoothing enabled, `/lixvo/local_opt` publishes pose, twist and covariance at valid measurement times. Its fixed-lag solver runs on a separate thread. It estimates Pose3, velocity and IMU bias using raw external IMU preintegration and robust FAST-LIO pose factors. It marginalizes expired states with a linearized Schur complement that retains the joint pose, velocity and bias covariance. `/lixvo/odom` remains the ESKF output. Set `global_odom_source` to `local_opt` to feed smoother poses into local ICP and the global graph. The shipped YAML, launch file and simulator default to `local_opt`. A node started without a parameter file retains the `eskf` fallback.
