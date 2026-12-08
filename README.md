# mola_glim_wrapper

MOLA wrapper for [GLIM](https://github.com/koide3/glim), Kenji Koide's
LiDAR-inertial mapping framework.

It provides:

- `mola::GlimOdometry`, a MOLA front-end module (`FrontEndBase` +
  `LocalizationSourceBase` + `MapSourceBase`), loadable from a `mola-cli`
  launch YAML.
- `mola-glim-cli`, an offline, loss-free CLI over the MOLA dataset sources:
  KITTI, rosbag1, rosbag2, MulRan and rawlog.
- Pipeline YAMLs for Oxford Spires, KITTI, BotanicGarden (Velodyne and
  Livox), Newer College (2020 and 2021), Grand Tour, FoMo, Odyssey, VBR,
  GEODE (one per device), TIERS, Hilti 2022, NTU VIRAL and MCD.

## Odometry only, on purpose

Upstream GLIM is a full SLAM system: an odometry front end, a sub-mapping
stage, and a global-mapping back end with loop closure and global
optimization. **This wrapper instantiates only the odometry stage**
(`glim::OdometryEstimationCPU`, a fixed-lag factor-graph estimator over
GICP/VGICP scan-to-model factors and preintegrated IMU factors).

That is deliberate. The wrapper exists to sit next to `mola_dlio_wrapper`,
`mola_fast_lio2_wrapper` and `mola_kiss_icp_wrapper` in a cross-method
odometry comparison, and a loop-closed, globally-optimized trajectory is not
comparable with those. If you want GLIM's full SLAM output, run upstream
GLIM.

## Build

Everything it needs is vendored under `third_party/` (see
`THIRD_PARTY_NOTICES.md`), so there is nothing to install first beyond the
system packages below:

- GTSAM >= 4.2 with `gtsam_unstable` (on ROS distros: `ros-$ROS_DISTRO-gtsam`)
- Eigen 3, Boost (graph, filesystem, serialization), spdlog, OpenMP
- MRPT and the MOLA core packages

```bash
cd ~/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --packages-select mola_glim_wrapper \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

The build compiles the vendored `gtsam_points` and `glim` as well, so a cold
build takes a couple of minutes. CUDA, the Iridescence viewer and OpenCV are
all switched off: none is available on the target hosts, and none is needed
for odometry.

## Run: offline CLI

```bash
# Oxford Spires
SEQ=/mnt/datasets/public/oxford-spires/2024-03-13-observatory-quarter-01
BAG=$SEQ/raw/ros2bag/1710338090_2024-03-13-13-54-51
env LIDAR_POSE_X=0 LIDAR_POSE_Y=0 LIDAR_POSE_Z=0.124 \
    LIDAR_POSE_YAW=180 LIDAR_POSE_PITCH=0 LIDAR_POSE_ROLL=0 \
    MOLA_USE_FIXED_LIDAR_POSE=true \
    IMU_POSE_X=-0.018771 IMU_POSE_Y=0.008218 IMU_POSE_Z=0.053526 \
    IMU_POSE_YAW=89.3737 IMU_POSE_PITCH=-0.1665 IMU_POSE_ROLL=-0.1287 \
    MOLA_USE_FIXED_IMU_POSE=true \
  mola-glim-cli \
    -c $(ros2 pkg prefix mola_glim_wrapper)/share/mola_glim_wrapper/pipelines/glim-oxford-spires.yaml \
    --input-rosbag2 "$BAG" \
    --lidar-topic /hesai/pandar --imu-topic /alphasense_driver_ros/imu \
    --output-tum-path /tmp/glim_oq01.tum

# KITTI odometry benchmark
KITTI_BASE_DIR=/mnt/datasets/public/kitti mola-glim-cli \
  -c .../pipelines/glim-kitti.yaml --input-kitti-seq 04 \
  --output-tum-path /tmp/glim_kitti04.tum

# A ROS 1 bag (BotanicGarden). A comma-separated list of bags is replayed as
# one continuous sequence.
mola-glim-cli -c .../pipelines/glim-botanic.yaml \
  --input-rosbag1 /path/to/1005_00_LIO.bag \
  --lidar-topic /velodyne_points --imu-topic /imu/data \
  --output-tum-path /tmp/glim_botanic.tum
```

`--output-tum-path` also writes `<base>_gt.tum` when the dataset module
provides ground truth.

## Run: online, through `mola-cli`

```bash
mola-glim-gui-oxford-spires /path/to/sequences/<sequence-name>/ [--headless]
```

which fills in the multipart bag slots and launches
`mola-cli-launchs/glim_from_oxford_spires.yaml`. Set
`MOLA_SAVE_TRAJECTORY=true` and `MOLA_TUM_TRAJECTORY_OUTPUT=<path>` to export
a trajectory from this path too.

Note the online path is **not** loss-free: scans go through a
`POLICY_DROP_OLD` worker pool, so an overloaded host drops them. The offline
CLI feeds one observation at a time and waits on `isBusy()`, which is what
makes it lossless.

## Determinism

`mola-glim-cli` defaults to `--num-threads 1`, and at one thread two runs of
one configuration produce **byte-identical** output.
This holds for runs that converge: three one-thread runs of a sequence where
GLIM diverges gave three different trajectories.

Above one thread they do not. GLIM's random-grid downsampling draws from a
per-thread RNG inside an OpenMP loop with a dynamic schedule and appends the
survivors through an atomic cursor, so which thread samples which voxel, and
the order the survivors land in, are both decided by the scheduler and not
by the RNG; that then moves k-NN tie-breaking and float summation order.
Measured on kitti-04, two runs at 4 threads differ by 0.27 m at their worst
pose and by 0.15 m RMS, which is larger than most of the parameter effects
in the tuning notes below.

One thread costs about 1.3x wall clock (33.3 s against 25.5 s on kitti-04),
because GLIM's time is dominated by its serial fixed-lag smoother. Every
OpenMP pragma in the vendored libraries carries an explicit `num_threads()`
clause and none reads `OMP_NUM_THREADS`, so the pipeline's `num_threads` is
the whole control. That includes the initial state estimation, which upstream
runs at the JSON's thread count instead (see `THIRD_PARTY_NOTICES.md`).
`--num-threads N` overrides it, an exported `GLIM_NUM_THREADS` overrides the
default, and the effective value is printed at startup so a threaded run and
a deterministic one never look alike.

The online (`mola-cli`) path keeps whatever the pipeline YAML says, since it
is already non-reproducible for a different reason: it drops scans under
load.

## Parameters

The pipeline YAML is the source of truth for everything this wrapper
exposes; the JSON directory in `glim-config/` supplies the handful of GLIM
parameters that have no programmatic path in (the crop-box filter, marginal
covariances). YAML defaults match upstream's JSON defaults, so an unset key
changes nothing.

| Key | What it is |
|---|---|
| `imu_pose_in_lidar` | GLIM's `T_lidar_imu`: the IMU frame expressed in the LiDAR frame. Goes in **uninverted** — unlike the Fast-LIO2 wrapper, whose extrinsic is the inverse of this one. |
| `baselink2lidar_pose_str` | `T_base_lidar`. Identity when the LiDAR is the reference frame. |
| `lidar_time_offset` | Seconds added to every LiDAR timestamp (default 0), for clouds stamped at another instant than the sweep start their per-point times count from (e.g. at its end, or when published) |
| `registration_type` | `GICP` (iVox target) or `VGICP` (voxelmap target) |
| `ivox_resolution`, `ivox_min_dist` | GICP target-map resolution |
| `vgicp_resolution`, `vgicp_voxelmap_levels` | VGICP target-map resolution |
| `distance_near_thresh`, `distance_far_thresh` | Range crop |
| `downsample_resolution`, `downsample_target`, `downsample_rate` | Input downsampling |
| `imu_acc_noise`, `imu_gyro_noise`, `imu_int_noise` | IMU preintegration noises: accelerometer and gyroscope noise densities, integration noise |
| `imu_bias_noise_acc`, `imu_bias_noise_gyro` | Bias random walks, m/s^3/sqrt(Hz) and rad/s^2/sqrt(Hz), scaled by sqrt(dt) between scans. The deprecated `imu_bias_noise` sets both. |
| `initialization_mode` | `ROBUST` (scan-matching odometry over an initial window, then gyro bias, gravity, velocity and accelerometer bias), `LOOSE` (deprecated upstream) or `NAIVE` |
| `initialization_window_size` | Minimum span, in seconds, of the scan history ROBUST/LOOSE bootstrap from (ROBUST also needs six scans), and therefore the least trajectory missing from the head of every run |
| `k_correspondences` | Neighbors used for the per-point covariance estimate |
| `smoother_lag` | Fixed-lag smoothing window, seconds |
| `num_threads` | Preprocessing, initial state estimation and per-factor parallelism |
| `glim_config_path` | GLIM's JSON config dir; empty resolves to the installed `glim-config/` |

Every one is overridable from the environment through the `${VAR|default}`
placeholders in the shipped pipelines (`GLIM_IVOX_RESOLUTION`,
`GLIM_NUM_THREADS`, ...). The former `GLIM_BIAS_NOISE` is now
`GLIM_BIAS_NOISE_ACC` and `GLIM_BIAS_NOISE_GYRO`: upstream changed what the
value means, so an old setting would not reproduce its old effect anyway.

`MOLA_GLIM_DUMP_ESTIMATED_GRAV=<path>` writes `<time> <gx> <gy> <gz>` per
scan, the same format the other wrappers' gravity dumps use. GLIM does not
estimate gravity as a filter state, so what this reports is the world gravity
rotated by the estimated attitude.

## Things worth knowing

- **GLIM stamps each pose at the START of its scan**, where Fast-LIO2 stamps
  at the end and MOLA-LO and DLIO at the middle. Against a reference on a
  different convention this is a half- or whole-period shift, which an
  aligned APE mostly absorbs and every relative metric does not. Measure it
  per dataset (sweep the applied offset, or check the nearest-tick residual)
  rather than assuming. With `ignore_point_timestamps: true` (clouds that are
  already motion-compensated, as in `glim-kitti.yaml`) a scan has no extent
  and the pose is stamped with the observation time.
- **The first few scans produce no pose at all.** The `ROBUST` and `LOOSE`
  initializations bootstrap the initial attitude and velocity from at least
  `initialization_window_size` seconds of scans (`ROBUST` also needs six,
  and IMU data), and `OdometryEstimationBase::insert_frame()` returns null
  until then. At the shipped 3.0 s that is typically ~30 scans missing from
  the head of the trajectory on a 10 Hz sensor.

  Shortening the window buys the head back and costs accuracy, monotonically.
  Measured on kitti-04 (271 scans) with `LOOSE`, before the single-threaded
  default landed, so the pose counts and stamps are exact and the APEs are
  draws:

  | `initialization_window_size` | poses | first stamp | APE RMSE |
  |---|---|---|---|
  | 0.2 | 269 | 0.108 s | 0.239 m |
  | 0.5 | 266 | 0.421 s | 0.207 m |
  | 1.0 | 261 | 0.942 s | 0.201 m |
  | 3.0 (shipped) | 242 | 2.921 s | 0.198 m |

  The shipped value is upstream's. It only costs meaningful coverage on short
  sequences -- 3 s is 11% of kitti-04 and under 1% of kitti-00 -- so a
  consumer that gates on trajectory coverage wants a floor for this method
  rather than a shorter window here.

- **`NAIVE` initialization is not a cheaper `LOOSE`.** It buys back exactly
  one scan (kitti-04 242 -> 241, oxford-spires 2863 -> 2864) and costs
  accuracy on both. Measured before the single-threaded default landed, so
  read the sign rather than the digits.
- **`k_correspondences` 10 is too few for a sparse LiDAR, and that is the one
  place these pipelines leave upstream's values.** All numbers below are
  single-threaded and therefore exactly reproducible; each is one run.

  BotanicGarden (16-ring VLP-16), scored the way the evaluation harness does
  (ground-truth body offset, +0.05 s onto the reference clock, every pose
  associated):

  | sequence | upstream 1.0 m / k 10 | shipped 0.3 m / k 20 |
  |---|---|---|
  | 1005_00 | 1.572 m | **0.624 m** |
  | 1018_00 | 0.095 m | **0.090 m** |
  | 1018_13 | 0.134 m | **0.080 m** |

  These three rows were measured with the trajectory reported in the LiDAR
  frame, before `glim-botanic.yaml` stated the LiDAR pose in base_link: they
  compare the two settings with each other and are not the numbers the
  current file gives.

  It is not only the hard sequence that improves: the two that were already
  good improve as well, which is what makes this a conditioning fix rather
  than a fit to one route. A finer target map alone does not do it -- at 10
  neighbors, 1005_00 gets *worse* going from 1.0 m to 0.3 m, and a 0.5 m run
  diverged outright to 17.9 m. Ten neighbors is not enough to condition a
  GICP covariance on 16 rings.

- **The same change is a net loss on KITTI, so the KITTI pipeline keeps
  upstream's values** and its first numbers are unretuned ones:

  | | shipped 1.0 m / k 10 | 0.5 m / k 20 |
  |---|---|---|
  | kitti-00 | 6.360 m | **4.417 m** |
  | kitti-02 | **12.462 m** | 17.913 m |
  | kitti-04 | 0.181 m | **0.161 m** |
  | kitti-05 | **1.790 m** | 2.218 m |
  | kitti-07 | 0.877 m | **0.853 m** |

  Three small wins against two large losses; summed APE is 21.7 m shipped
  against 25.6 m. Note kitti-08 is deliberately absent: its published ground
  truth is known-faulty, so it cannot arbitrate anything.

  This table was measured while `glim-kitti.yaml` let the adapter synthesize
  per-point times for these clouds, which are already motion-compensated. It
  compares the two settings with each other in those runs and has not been
  repeated, so it does not say whether the same holds for the current file.
  The current file (`ignore_point_timestamps: true`, 1.0 m / k 10) gives
  kitti-00 4.653 m, kitti-02 6.511 m, kitti-04 0.231 m, kitti-05 1.603 m and
  kitti-07 0.372 m.

- **Oxford Spires is also best where it ships** (64-ring Hesai QT64,
  observatory-quarter-01): 0.093 m at `ivox_resolution` 0.5 /
  `k_correspondences` 10, against 0.099 m at k 20. Left where it is.

- **KITTI has no IMU**, so `--input-kitti-seq` wraps the dataset in a
  decorator that synthesizes a constant-gravity, zero-rate IMU sample before
  each scan — the same technique, constant and rate as the DLIO and Fast-LIO2
  wrappers, so the methods are fed identically. Other LiDAR-only inputs
  (e.g. MVSim synthetic rawlogs, see `pipelines/glim-mvsim.yaml`) get the
  same decorator with `--synthetic-imu`.
  `MOLA_KITTI_SYNTH_IMU_PER_SCAN=N` raises the rate; measured on kitti-04 it
  makes things slightly worse (0.197 m at N=10 against 0.182 m at N=1) and
  breaks that comparability, so leave it alone unless you are studying it.
  Both synthetic-IMU pipelines keep `initialization_mode: LOOSE` rather than
  upstream's `ROBUST`: with a zero-rate IMU, `ROBUST` takes any turn in its
  window for a gyro bias (kitti-04 0.208 m against 0.181 m, kitti-07 1.258 m
  against 0.877 m).

## License

BSD-3-Clause, for every file written for this package. See `LICENSE`, and
`THIRD_PARTY_NOTICES.md` for the vendored MIT / BSD-2-Clause code under
`third_party/`, which is permissive throughout and imposes nothing further.

One caveat on the *binaries*: `mola::GlimOdometry` derives from
`mola_kernel`, and the CLI's dataset readers come from
`mola_input_{rawlog,rosbag2,kitti_dataset,mulran_dataset}`, all of which are
GPL-3.0. The sources here stay BSD-3-Clause and can be reused as such, but
anything linked against those MOLA packages is a combined work that has to be
distributed under GPL-3.0. This is the same arrangement `mola_bridge_ros2`
and `mola_traj_tools` already use.
