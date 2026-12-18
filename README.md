# SE(3) global fusion

This ROS 2 node estimates the alignment between Leg-KILO's local LiDAR–inertial
odometry and an SBG Ellipse-D's global observations. It consumes LIO odometry,
INS position/orientation, raw GNSS fixes and heading/course. It publishes
`map -> odom` and global odometry. Leg-KILO owns `odom -> base_link`: local
odometry remains continuous while global corrections may move or jump `map`,
following the REP-105 frame separation.

The target installation is a Porsche in the Carrera Panamericana, with one
fixed transverse-Mercator origin per stage and a stationary start. The node
runs on that car with `config/vehicle.yaml`. That file takes the SBG lever arm
from the car geometry (roof Ellipse-D IMU in `base_link`, rear axle) and a
measured extrinsic pitch of -1.45 deg. Roll, yaw and the LIO time offset are
not calibrated. The car's SBG driver publishes NED/FRD (`use_enu: false`), so
the vehicle config sets `sbg_ned: true`.

Start with [architecture](docs/ARCHITECTURE.md). The companion LIO (Car-KILO,
a modification of [Leg-KILO](https://github.com/ouguangjun/Leg-KILO)) owns
sensor processing, local odometry and its own timing acceptance.

**Status:** research code, under active development. The recorded datasets
and bags used for tuning are not part of this repository.

## Deliberate choices

| Choice | Reason and current scope |
| --- | --- |
| Vehicle-pivot SE(3) error state | Express translation uncertainty at the predicted SBG position so a distant map origin does not turn a small rotation correction into an artificial large translation error. |
| Measurement-time updates against interpolated LIO history | Compare each global observation with the vehicle pose at its stamp, rather than the newest received LIO pose; bounded rewind also handles some cross-source late arrivals. |
| INS translation-bias random walk | Let GNSS anchor the datum while INS supplies a smooth relative solution despite a changing position disagreement. The vehicle YAML sets `ins_bias_std: 0.0`: with a bias walk the INS gives only relative position, and the raw GNSS fix (which wanders by metres) becomes the only absolute datum, so the parked car drifted. |
| Robust weighting | Downweight large position innovations instead of repeatedly discarding all recovery information; `robust_k: 2` is enabled, while physical heading and INS attitude gates remain hard. |
| Output correction limiting | Bound the publication's alignment correction without clipping the estimator or the car's actual LIO motion; speed/acceleration limits default to zero/off; the vehicle YAML sets 1.0 m/s and 1.0 m/s², on top of the 2 s blend. |
| Guarded single re-anchor | Permit one qualified translation snap after a long GNSS outage when the bounded output cannot catch up; default off; the vehicle YAML enables it (5 m offset, 5 s confirmation, 1.5 m maximum std), with receiver/innovation/motion confirmation and explicit rearming. |

The filter also supports IEKF iterations and adaptive measurement noise. Vehicle
YAML deliberately leaves these at one iteration and adaptive alpha zero; in
offline tuning they changed the objective by less than 0.1 %.

## Frames and clocks

Write `X = T_map_odom`, `L = T_odom_liobody`, and
`E = T_liobody_sbgbody`. The global sensor prediction is `X L E`; the published
LIO-body pose is `X_published L`. Extrinsic translation is in LIO-body axes and
rotation is `Rz(yaw) Ry(pitch) Rx(roll)`. The node neither looks up extrinsics in
TF nor transforms incoming messages according to their frame IDs.

In the companion's present LIO path, `base_link` denotes the **Ouster IMU origin
and axes**, not automatically the axle centre or a calibrated vehicle frame.
The SBG INS reference point and GNSS antenna must be reconciled with this
physical point. This node currently uses one extrinsic for both INS and raw
GNSS; it has no separate antenna lever-arm model.

`map_projection: tm` uses WGS84 transverse Mercator, scale 1, central meridian
at the stage-origin longitude, projected origin subtraction, and
`z = altitude - origin_altitude`. There is no geoid/vertical-datum conversion.
Grid convergence rotates SBG orientation and course into map axes. The code
assumes the driver's quaternion/velocity conventions are already compatible
with ENU; it does not convert arbitrary NED inputs. Supply
`map_origin_lla: [latitude_deg, longitude_deg, altitude_m]` for each stage.
The distributed `[0.0]` sentinel instead chooses the first projected valid
GNSS/INS position. UTM remains supported in code, but the operating requirement
here is one TM origin per stage. Restarting with the sentinel can change the
map origin.

The core uses message **header stamps**. `lio_time_offset_s` is added only to
the LIO stamp used by the core; output odometry and TF retain the original LIO
header stamp. Thus core CSV `t` and outgoing ROS stamps can differ. The
`recovery.csv` records both. A calibrated zero offset is appropriate only when
the actual clocks and receiver latency justify it.

For the recorded Porsche bag used in development, the full offset is
`1786648950.998096 s = 1786648950.918096 s + 0.080 s`: an epoch conversion plus
a bag-specific receiver-lag correction. The `porsche_full` CSVs already have
the epoch conversion; their additional tuning offset is only `0.08 s`.
Do not copy either constant to the live car or add the epoch conversion twice.
Offline `--lio-latency` (default `-0.06 s`) changes simulated arrival order;
`--lio-time-offset` changes measurement time. They are different operations.

LIO history spans 10 s, uses SE(3) interpolation and does not extrapolate.
Covered observations are processed in timestamp order, with a bounded 2 s /
512-observation rewind. The ROS wrapper still rejects decreasing stamps within
each source, and INS nav/quaternion pairing depends on which quaternion has
already arrived. This is not invariance to arbitrary DDS scheduling.
`max_measurement_delay_s: 0.05` appears in the YAML but is not read by this node.

Start stationary and keep the stationary interval the companion LIO needs for
its initialization. The fusion node does not enforce a startup dwell. Valid INS heading can seed
alignment while stopped; GNSS course cannot, and the configured deferred seed
waits for usable heading if INS is absent.

## ROS interface

Names below are node defaults and the vehicle recipe, before ROS remapping.
The executable is `fusion_node`; its node name is `/se3_global_fusion`.
Subscriptions use sensor-data QoS (best effort, volatile), depth 200 except
quaternions at depth 1000.

| Subscribed topic | Message type | Topic parameter / condition |
| --- | --- | --- |
| `/lio/odometry` | `nav_msgs/msg/Odometry` | `lio_topic`; always |
| `/sbg/gps_pos` | `sbg_driver/msg/SbgGpsPos` | `gnss_topic`; `use_gnss_position` |
| `/sbg/gps_vel` | `sbg_driver/msg/SbgGpsVel` | `gnss_velocity_topic`; `use_course_heading` |
| `/sbg/ekf_nav` | `sbg_driver/msg/SbgEkfNav` | `ins_nav_topic`; INS pose or INS heading enabled |
| `/sbg/ekf_quat` | `sbg_driver/msg/SbgEkfQuat` | `ins_quat_topic`; INS pose or INS heading enabled |
| `/sbg/status` | `sbg_driver/msg/SbgStatus` | `sbg_status_topic`; always, cached receiver-health flags |

| Published topic | Message type | Meaning |
| --- | --- | --- |
| `/localization/odometry_global` | `nav_msgs/msg/Odometry` | `output_topic`; map-frame LIO-body pose at each accepted initialized LIO tick, child `base_link` by default |
| `/tf` | `tf2_msgs/msg/TFMessage` | Dynamic `map -> odom`, when `publish_tf` is true; same stamp as global odometry |
| `/localization/fusion_nis` | `std_msgs/msg/Float64` | Fixed name; position/full-pose update NIS, before robust scaling; no timestamp and no standalone-heading sample |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Fixed name; health, source availability, uncertainty and innovation status; map frame as `map_origin_lat_deg` / `map_origin_lon_deg` / `map_origin_alt_m` (`nan` until georeferenced) and `map_projection` (`tm`: WGS84, scale 1, central meridian = origin longitude; `utm`: `map_utm_zone`) |
| `/localization/health` | `av_msgs/msg/LocalizationHealth` | `localization_health_topic`; only when built with `av_msgs` (see Build); the `/diagnostics` judgement in av_msgs terms for the supervisor and HMI (OK, not DEGRADED, during the pre-fix LIO passthrough and on INS heading loss with course fallback), best-effort depth 1, `localization_health_rate_hz` (20) |

The ordinary publishers have depth 10 with default reliable/volatile QoS; TF
uses the tf2 broadcaster's QoS. Standard ROS infrastructure additionally
subscribes to `/clock` (`rosgraph_msgs/msg/Clock`) when `use_sim_time` is enabled,
and publishes `/rosout` (`rcl_interfaces/msg/Log`) and `/parameter_events`
(`rcl_interfaces/msg/ParameterEvent`) under the usual rclcpp settings. Parameter
services are services, not additional sensor topics.

There is no `/sbg/gps_hdt`, raw IMU, wheel, point-cloud or `/imu/odometry`
subscription in this node. Diagnostics do not constitute an output-inhibition
policy. No global odometry is emitted while LIO is absent. Incoming LIO twist
and its covariance are copied; incoming pose covariance is not fused. The
published pose covariance is the internal alignment covariance block, without
LIO uncertainty or output-lag uncertainty; do not interpret it as a validated
covariance of the published body pose.

## Build

**Source a ROS Humble environment with the SBG driver overlay first
(`$SE3_ROS_ENV` below), or CMake fails with `ament_package`.**

```bash
source "$SE3_ROS_ENV"   # ROS Humble + sbg_driver (+ Leg-KILO for the demo scripts)
git clone https://github.com/JulesDeLaT-ITESM/se3_global_fusion.git
cmake -S se3_global_fusion -B build_se3 \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build_se3 --parallel 2
ctest --test-dir build_se3 --output-on-failure
```

Dependencies are C++17, ament/rclcpp, the ROS message packages above, tf2,
Eigen3, GeographicLib and the
[`sbg_driver`](https://github.com/SBG-Systems/sbg_ros2_driver) message
definitions. `av_msgs` is optional: it is our team's interface package and is
not public. Without it, `fusion_node` builds and behaves the same but does not
publish `/localization/health`. In a colcon workspace that does contain
`av_msgs`, build it before this package, because `package.xml` does not list it.
`manif` and `tl::optional` are vendored. Iridescence is optional; without it
CMake skips `trajectory_viewer`. `offline_filter` has no ROS runtime dependency,
but configuring this package still requires the ROS build environment.
For a ROS workspace installation, source the same environment before
`colcon build --packages-select se3_global_fusion`, then source its install
setup. The direct build above is sufficient for the binary commands below.

## Run the node

Bring up the SBG driver and the calibrated companion LIO separately. This
repository contains no integrated vehicle launch. Supply a real stage/calibration
parameter file under the `se3_global_fusion: ros__parameters:` key, including
origin, physical extrinsic, heading convention and measured LIO time offset.
The following uses an external file that the operator must provide:

```bash
source "$SE3_ROS_ENV"
cd se3_global_fusion
fusion_log=$(mktemp -d /tmp/fusion-live.XXXXXX)
../build_se3/fusion_node --ros-args \
  --params-file config/vehicle.yaml \
  --params-file /absolute/path/stage_calibration.yaml \
  -p csv_dir:="$fusion_log"
```

`launch/demo.launch.py` starts only fusion and forces simulation time. Its
historical defaults override the topic to `/Odometry` and offset to zero, even
when a vehicle config is passed. For an installed offline ROS chain, explicitly
set `lio_topic:=/lio/odometry` and the dataset's calibrated offset. The older
`run_demo.sh`/`run_ros_check.sh` wrappers keep their original clock recipes and
reuse output directories.

## Offline CSV deliverables

The datasets below are **not included**; `deliverables/csv/` is empty in the
repository. `porsche_full` holds logged LIO, GNSS, course and INS.
`cedes_semisynth` holds real LIO, simulated GNSS and independent reference
`truth.csv`; it is not a second real-GNSS vehicle validation. The commands show
the expected layout for your own logs (`fusion_node` writes the same CSVs when
`csv_dir` is set). Cartesian CSVs
are already projected; ordinary offline mode does not redo the ROS projection.
Use a fresh `--out` directory: without it, the binary writes into its input
directory and can overwrite saved `fused.csv`/`nis.csv`.

A GNSS/course run using the vehicle's fallback tuning and the Porsche CSV
clock correction is:

```bash
cd se3_global_fusion
fusion_out=$(mktemp -d /tmp/fusion-csv.XXXXXX)
../build_se3/offline_filter deliverables/csv/porsche_full \
  --out "$fusion_out" --lio-time-offset 0.08 \
  --q-pos .06 .06 .30 --q-rot-deg .03 .03 .45 \
  --heading-min-speed 1.5 --heading-std-deg 22 --defer-position-seed \
  --output-blend-s 2 --robust-k 2
python3 scripts/eval_fusion.py "$fusion_out" \
  deliverables/csv/porsche_full/gnss.csv deliverables/csv/porsche_full/gpsvel.csv
```

Add `--ins deliverables/csv/porsche_full/ins.csv` to a fresh run to enable INS
pose/heading (add `--ins-bias-std` to model the INS as relative only). INS CSV columns are
`t,t_hdr,x,y,z,roll,pitch,yaw,sx,sy,sz,sroll,spitch,syaw,mode,pos_valid,att_valid,hdg_valid`:
`t` is arrival, `t_hdr` measurement time, angles/stds are radians.
LIO is `t,x,y,z,roll,pitch,yaw`; fix and course schemas are in their CSV headers.
Ordinary offline mode simulates arrival order and shares `FusionCore`; it is
not an exact replay of ROS callback order, wrapper health, LIO reset guards or
publication recovery.

For the two-dataset objective (full runs and 60 s outages), use a fresh directory:

```bash
fusion_objective=$(mktemp -d /tmp/fusion-objective.XXXXXX)
OFFLINE_FILTER=../build_se3/offline_filter \
  python3 scripts/objective.py --json --keep "$fusion_objective" -- \
  --lio-time-offset .08 --q-pos .06 .06 .30 --q-rot-deg .03 .03 .45 \
  --heading-min-speed 1.5 --heading-std-deg 22 --defer-position-seed \
  --output-blend-s 2 --robust-k 2
```

Verify that the JSON contains **both** `porsche` and `cedes_semisynth`; the
standalone script skips absent datasets. Its objective averages
`XY p90 + 0.5 × mean(outage XY max) + 0.1 × acceleration p99 + 0.2 × yaw std`.
The script uses Cedes `truth.csv` automatically; the simple `eval_fusion.py`
CLI uses the supplied fixes, so use its `metrics(..., truth_csv=...)` API to
reproduce the reference-based Cedes scores. Porsche fix residuals are in-sample,
not independent absolute-position accuracy.

## Fault tests

`scripts/fault_harness.py` replays one recorded drive through the ROS node and
injects one fault (GNSS outage, jump, INS restart, heading loss, LIO gap or
restart, time jump, duplicates, out-of-order or stale data);
`scripts/run_faults.sh` runs the set. Point `SE3_FAULT_BAG`,
`SE3_FAULT_LIO_CSV` and `SE3_FAULT_LIO_OFFSET` at your own recording and
`FUSION_NODE` at the binary. Repeated ROS replays of the same input are not
bit-identical (DDS scheduling), so compare runs against that noise, not
against zero.

## Known limitations

- One extrinsic serves both the INS reference point and the GNSS antenna;
  there is no separate antenna lever arm, which matters on the raw-GNSS fallback.
- The INS pose and the raw GNSS from the same Ellipse-D are fused as if they
  were independent.
- With `robust_k > 0` large position innovations are down-weighted instead of
  rejected, so `reinit_after_rejections` does not trigger.
- Input health does not flag a source that has been absent since start.
- No geoid or vertical-datum conversion; heights are relative to the origin.
- The published pose covariance is the alignment covariance only (see above).

## Repository map

| Location | Purpose |
| --- | --- |
| `src/fusion_node.cpp` | ROS adapters, projection, validity/pairing, health, output and logging |
| `include/se3_global_fusion/` | Alignment filter, measurement queues/history/rewind, LIO/output guards, input health and exact core trace |
| `src/offline_filter.cpp` | Ordinary CSV simulation and exact-transcript paired comparison |
| `config/`, `launch/` | Example demo/vehicle parameters and fusion-only demo launch |
| `scripts/` | Scoring, objective, calibration helpers, fault harness and older wrappers |
| `deliverables/csv/`, `deliverables/figures/` | Output folders for runs (empty in the repository) |
| `test/` | Filter, robustness, input-health and core-trace tests (`ctest`) |
| `docs/` | Architecture |
| `third_party/` | Vendored [manif](https://github.com/artivis/manif) (MIT) and [tl::optional](https://github.com/TartanLlama/optional) (CC0) |

## License

Apache-2.0, see [LICENSE](LICENSE). Vendored code keeps its own license.
`config/porsche_ouster_demo.yaml` is adapted from Leg-KILO (MIT).
