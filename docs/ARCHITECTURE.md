# Architecture: SE(3) alignment and publication

This describes the implementation, including the robustness and
re-adjudication changes. It is not a vehicle acceptance report: **not yet
validated on the vehicle**. [README](../README.md) provides commands and the
complete topic/type table.

## Node graph and ownership

```mermaid
flowchart LR
  O[Ouster LiDAR and IMU] --> K[Leg-KILO LIO in companion repository]
  K -->|nav_msgs/Odometry: /lio/odometry| W[ROS wrapper: fusion_node]
  S[SBG Ellipse-D driver] -->|SbgGpsPos: /sbg/gps_pos| W
  S -->|SbgGpsVel: /sbg/gps_vel| W
  S -->|SbgEkfNav: /sbg/ekf_nav| W
  S -->|SbgEkfQuat: /sbg/ekf_quat| W
  S -->|SbgStatus: /sbg/status| W
  W -->|validated, projected, stamped observations| C[FusionCore: queues, LIO history, rewind]
  C --> F[Se3Filter: alignment and optional INS bias]
  F --> P[Blend, OutputGuard, optional OutputRecovery]
  W -->|accepted continuous LIO| P
  P -->|nav_msgs/Odometry| G["/localization/odometry_global"]
  P -->|tf2_msgs/TFMessage| T[map to odom]
  K --> U[odom to base_link]
  W --> D["/diagnostics and /localization/fusion_nis"]
  W --> R[CSV logs and exact core transcript]
```

The arrows are data flow, not separate ROS processes inside fusion. The node
runs through `rclcpp::spin` with ordinary callbacks; it has no separate solver
thread or TF listener. SBG status is cached directly by the wrapper, not fused
as a pose. Fusion never feeds a correction back into Leg-KILO.

The TF chain is:

```text
map -- fusion publication --> odom -- Leg-KILO --> base_link
                                                   |
                                      physical LiDAR/IMU calibration
```

In the companion's current LIO configuration, `base_link` is the Ouster IMU
reference point/axes. A frame name does not relocate it to an axle or rotate it
into vehicle axes. Fusion uses incoming numerical poses as supplied, without
checking/translating their frame IDs. The sole configured rigid transform is
`E = T_liobody_sbgbody`; both INS and raw GNSS use it. Separate GNSS-antenna and
INS reference points are not modelled independently.

## Frames and state

`X = T_map_odom` aligns local odometry `L = T_odom_liobody` with global
observations. The predicted sensor pose is `Zhat = X L E`. With pivot
`c = translation(Zhat)`, the six-dimensional error is ordered translation then
rotation and acts as

```text
X_true = Trans(c) Exp([rho, theta]) Trans(-c) X
```

The error components are in map axes at the vehicle/sensor pivot. This avoids
expressing yaw uncertainty as a large position uncertainty merely because the
vehicle is far from the map origin. Moving the pivot requires an adjoint
covariance transport. This is distinct from the tangent-coordinate reset after
injecting an estimated error, and from hard filter reinitialization.

With `ins_bias_std > 0`, the estimator additionally maintains a 3D map-axis INS
translation bias `b`, its covariance `Pbb`, and pose/bias cross covariance
`Pxb`. INS translation observes `translation(X L E) + b`; raw GNSS observes
`translation(X L E)`. The joint covariance is 9×9. This is an INS position-datum
bias, not an IMU accelerometer/gyro bias and not an independently observed
vehicle velocity.

The ROS projection is in [fusion_node.cpp](../src/fusion_node.cpp): WGS84 TM at
the stage origin, scale 1, projected origin subtraction, relative altitude.
Optional UTM fixes a zone from the configured/first origin. A three-value LLA
parameter fixes the origin; the one-value sentinel allows the first valid
projected fix **or INS nav** to establish it. There is no geoid correction.
`toGrid()` applies `Rz(grid_convergence)` to the assumed ENU quaternion.
Full INS uses convergence computed at its projected nav position; standalone
quaternion heading and course use the **latest** projected position's cached
convergence. They are not each projected at their own simultaneous location.

## ROS adaptation before the core

The wrapper's `ordered()` rejects duplicate/decreasing header stamps in each
fix, velocity, nav and quaternion stream; `LioGuard::accept()` enforces the
corresponding rule for LIO. These checks precede core rewind; a dropped
same-source packet cannot be recovered by the core. The callbacks perform
these additional operations:

| Callback | What reaches the core |
| --- | --- |
| `onFix` | Computed receiver solution with finite LLA, projected XYZ, scaled/floored standard deviations. Nonfinite/nonpositive raw std becomes 1 m for ordinary fusion. The separate recovery qualification is stricter and preserves a validity flag. |
| `onVel` | Computed velocity solution; horizontal speed, `atan2(vy,vx) + convergence`, and course std `atan2(horizontal velocity std, speed)`. Speed, finite values and heading gates are handled downstream. |
| `onQuat` | Finite nonzero quaternion normalized and retained in a 1000-message buffer. A heading-valid quaternion can also supply standalone INS yaw at intervals of at least 0.1 s once projection is ready. |
| `onNav` | Mode at least `ins_min_solution_mode` (default 4), valid position/attitude/heading and finite LLA. At intervals of at least 0.1 s it pairs with the nearest **already buffered** quaternion within 0.01 s, projects position and supplies a full INS pose/covariance. |
| `onLio` | Finite, ordered pose at header stamp plus `lio_time_offset_s`, optionally screened for future stamps and rebased across a detected odometry restart; adds history and publishes only if initialized. |

A nav sample without an already available quaternion is not retried when the
quaternion arrives. Its decimation timestamp has already advanced. Nav status
gates and quaternion pairing therefore remain a source of live scheduling
differences even with measurement-time fusion.

The INS covariance is diagonal from reported standard deviations, with default
position floors `[0.05, 0.05, 0.10] m` and rotation floors
`[0.2, 0.2, 0.3] deg`; nonfinite entries get a large variance. Raw GNSS uses
`gnss_r_scale`, `gnss_r_std_min`, and a separate vertical scale. Logged ordinary
GNSS CSV retains the receiver's raw std fields, whereas the exact core trace
retains the actual floored values sent to the core.

## History, scheduling and bounded rewind

[FusionCore](../include/se3_global_fusion/fusion_core.hpp) owns a 10 s LIO pose
history and sorted observation queues capped at 4000 per queue. It stores
cumulative 3D LIO path distance along with poses. For bracketing poses it uses

```text
L(t) = L0 Exp(s Log(L0^-1 L1)),  s = (t - t0)/(t1 - t0)
```

and linearly interpolates accumulated distance. There is no extrapolation.
Future observations wait for a covering LIO sample; observations older than
retained coverage are dropped. The exact-endpoint roundoff issue F14 remains
open: interpolation can differ from the endpoint at approximately machine
precision even though the pose is numerically equivalent.

`process()` chooses the earliest covered observation. Equal-time priority is
INS pose, GNSS fix, INS heading, then course. Core finite/PSD checks protect
history and measurements. Valid observations with the same source and stamp
are deduplicated; the first valid one wins. Different sources at the same time
remain distinct.

For a late observation inside the retained **2 s / 512-observation** window,
`assimilate()` restores the checkpoint immediately before its insertion point,
then reapplies later observations in order. The checkpoint includes alignment,
joint bias covariance, adaptive-noise state, source freshness, process time and
distance, rejection streak and accounting. Data before retired history is
rejected. Rewind is bounded, not a general smoother over the entire drive.

Only the newly arriving observation triggers external update callbacks;
reapplied observations are silent. Restored/recomputed accepted/rejected
counters need not be monotonic in callback order. Publication history cannot
be retracted, so the live output/blend state is preserved and the next LIO tick
starts from what the consumer has actually seen. Deferred startup heading
caches and wrapper pairing also mean this mechanism does not make all arrival
orders equivalent.

## Initialization, prediction and updates

1. **Seed.** A valid full INS pose can initialize directly. Otherwise a fix
   can seed position with a heading within `heading_max_dt_s` (0.15 s in the
   vehicle recipe). INS heading works at zero speed; course needs speed above
   the configured threshold (1.5 m/s in vehicle YAML). If heading sources are
   enabled but no heading is usable, `defer_position_seed` retains the fix to
   await heading. If both heading sources are disabled, position-only seeding
   is allowed. Fusion itself imposes no stationary dwell.
2. **Predict at observation time.** The alignment mean stays fixed between
   observations. The filter transports covariance to the new pivot and adds
   `Q_time * dt + Q_distance * ds`; std parameters are squared to form noise
   rates. INS bias has its random-walk time noise. Prediction is driven by
   processed observations, not every LIO publication. During complete aid loss
   covariance can remain frozen until the next observation accounts for the
   elapsed time/distance; reported covariance alone is not an outage detector.
3. **Select sources.** Full INS is considered live for 1 s after its last
   processed pose, including rejected poses. In the legacy bias-disabled path,
   live INS suppresses raw fixes and standalone headings. With bias enabled,
   fixes remain active to anchor the common datum. Standalone INS heading is
   used when full INS is not live; an accepted INS heading suppresses course
   for 1 s. Thus “raw GNSS is fallback only” is not the bias-enabled behavior.
4. **Update.** Position uses the vehicle-pivot Jacobian; yaw uses the predicted
   sensor forward direction. Full legacy INS uses an SE(3) pose residual. With
   bias enabled, INS translation and bias update jointly, while INS attitude
   retains a separate hard statistical gate. First INS contact after an
   existing seed initializes `b = z_INS - predicted_position`,
   `Pxb = -P[:, translation]`, `Pbb = P_position + R_INS`, protecting the existing
   pose. If INS itself supplied the initial seed, that seed is still trusted.
5. **Gate/weight.** `robust_k > 0` scales measurement covariance by
   `max(1, NIS / k²)` for the robust paths. NIS is computed before this scaling.
   The physical heading residual limit (30 degrees in the recipe) and the
   split INS attitude gate remain hard. Factorization, finite and PSD checks
   reject malformed numerical inputs. Optional IEKF iterations hold the prior
   fixed and update covariance once. Optional adaptive R uses prior innovation
   history with bounded scale `[1,25]`; it is off in vehicle YAML.
6. **Inject and transport.** Joseph-form covariance updates are followed by
   error injection. `Se3Filter::correct()` currently applies the left-Jacobian
   tangent reset `P <- J_l(delta) P J_l(delta)^T`, and transports
   `Pxb <- J_l(delta) Pxb`. This fix is implemented and tested.
7. **Handle rejection streaks.** After `reinit_after_rejections` (default 5),
   the GNSS position path can reseed translation while retaining rotation.
   Legacy full INS can reinitialize its full pose. Bias-enabled INS rejection
   does not trigger that hard reset. These estimator reinitializations are
   distinct from the publication-only re-anchor below.

The estimator lives in [se3_filter.hpp](../include/se3_global_fusion/se3_filter.hpp).
Map-axis process noise is defined at the moving pivot, not in vehicle axes.
Neither robust weighting nor relative bias removes correlation between the
Ellipse's INS and raw GNSS, or proves calibration/absolute accuracy.

## Publication, restart continuity and recovery

The filter's internal alignment and its published alignment are different
objects. `advanceOutput()` accumulates alignment changes and blends each with
`w(u) = 10u³ - 15u⁴ + 6u⁵`, over `output_blend_s` (2 s in vehicle YAML), at LIO
rate. LIO motion itself is not delayed. Overlapping corrections mean this
blend is not a hard bound on total published acceleration.

[OutputGuard](../include/se3_global_fusion/output_guard.hpp) is enabled only
when **both** `output_correction_speed_mps` and
`output_correction_accel_mps2` are positive; each defaults to zero. With it
enabled, `publicationTarget()` uses the internal estimate's position at the
current LIO pose and the existing blend's orientation. It avoids applying a
second translation delay on top of the old blend. The guard never writes the
filter's estimate or covariance.

Its correction compares two alignments at the **same current LIO pose**:

```text
c_i = position(O_i L_i) - position(O_(i-1) L_i)
v_correction = c_i / dt
```

This excludes vehicle travel. A LIO gap longer than 0.15 s spends only a 0.1 s
correction budget at the next publication; missing-output travel is scored
separately. The next correction velocity uses the observable step divided by
the actual interval. Nonfinite input holds the previous finite output even
when the limiter is disabled; valid disabled inputs pass through exactly.

[LioGuard](../include/se3_global_fusion/lio_guard.hpp), also off by default,
detects translation jumps exceeding `lio_reset_jump_m` plus twice predicted
travel. It extrapolates body twist estimated from prior pose increments (not
the incoming odometry's twist field) for at most 1 s and installs a
rebase `B`, so continuous internal LIO is `L = B L_raw`. Fusion then broadcasts
`O B`, not just `O`, ensuring the received TF chain closes:

```text
published global body pose = O B L_raw = (published map->odom) (raw odom->body)
```

This detects a particular reset pattern, not every rotation-only, small or
long-gap restart. The optional future-stamp guard compares against the maximum
of node clock and other received source times. It is off at its zero default.

`OutputRecovery` implements a separate optional publication snap. A nonzero
`output_reanchor_offset_m` requires the limiter. The Plan-A profile is 50 m,
confirmation 5 s, maximum receiver std 1 m; these are not enabled in vehicle
YAML. A snap requires all of the following:

- A previously observed healthy GNSS stream followed by at least 30 s without
  qualified received fixes; startup alone is not an outage episode.
- Published/internal translation lag above the configured threshold.
- At least ten distinct ordered fixes spanning the confirmation interval,
  fresh within 0.5 s, computed solution and accepted receiver type/status,
  positive finite raw uncertainty below the threshold.
- A disposable hard-gated GNSS update with NIS at most 9, unaffected by robust
  weighting in the actual estimator.
- GNSS displacement agreeing within 1 m with LIO sensor-point displacement,
  using one fixed alignment rotation over the qualification interval.

Qualification is checked again at publication. The snap changes publication
translation, resets correction velocity, and leaves the estimator untouched.
It consumes the episode. Rearming needs simultaneous healthy GNSS and low lag
(at most 0.5 m) for 10 s, then a new 30 s outage. Convergence clears after 2 s
of low lag. The logged settle time is a stationary-target estimate, not a
promise for a moving target. Coherent receiver bias can satisfy these checks;
this is not an independent GNSS integrity monitor. **unvalidated on the vehicle**.

The published odometry and TF use the original LIO header stamp. Pose is
`O L`; twist and twist covariance are copied from LIO. Pose covariance copies
the filter's six-dimensional alignment block without adding LIO uncertainty,
output lag, or an extra pivot transport to the current published body. There
is no global-pose output without accepted LIO, even if GNSS/INS continues.

## Health and evidence boundary

The 1 s node-clock health timer publishes `/diagnostics`. A 20 Hz timer
(`localization_health_rate_hz`) publishes the same evaluation as
`av_msgs/LocalizationHealth` on `/localization/health`, faster than the
supervisor's 0.2 s staleness limit; it does not tick the re-anchor
qualification, so it leaves the fused output unchanged. A separate 100 ms
node-clock poll detects INS availability changes, with a 1 s freshness limit.
[InputHealth](../include/se3_global_fusion/input_health.hpp) gives source-loss
messages precedence over an existing innovation warning; an older run's
`NOT_MEASURED` detection was a scoring/message-priority failure, not absence of
all diagnostics. Simulated-clock stalls can stall these timers. SBG status is
cached without an age timeout. A diagnostic ERROR does not by itself suppress
all publications.

`/localization/fusion_nis` covers position/full-pose callbacks, not standalone
headings. The wrapper warns on rejection or NIS above 16.81; that reporting
threshold is not a dimension-specific acceptance decision for every update.

With `csv_dir` set to an existing writable directory, ordinary CSVs record
LIO, GNSS, course, published poses and innovations. `recovery.csv` synchronizes
raw/rebased LIO, internal/published alignment and pose, TF, bias, full 9×9
covariance and recovery fields. An event count and reason identify publication
re-anchors separately from estimator resets.

[core_trace.hpp](../include/se3_global_fusion/core_trace.hpp) records exact
inputs immediately before `addLio/addFix/addCourse/addIns/addInsHeading`, at
17 significant digits, in callback order, including full INS covariance. A
footer verifies completeness. `core_trace.args` serializes the core settings
and a common source/build ID. Opening the trace/config is fail-fast; the older
statement that all CSV-open failures are silent no longer describes this
boundary. Ordinary CSV stream opens do not all receive equivalent checks.

Transcript replay in [offline_filter.cpp](../src/offline_filter.cpp) preserves
one immutable event vector for OFF, ON and OFF-repeat in one process. It tests
exact equality of internal state, joint covariance and relevant counters,
while allowing publication differences. It refuses incompatible builds,
incomplete traces, tuning overrides and nonzero publication re-anchor. Raw
packets dropped before the core, ROS pairing/projection decisions, and the
re-anchor's additional clock/health events are outside this certificate.

Ordinary CSV mode reconstructs inputs and simulated arrival order instead. It
cannot recover numeric INS or callback order from an old `wire.jsonl` containing
only LIO, global odometry and TF. A guard comparison therefore needs one exact
transcript, one pinned executable, and OFF/ON/OFF-repeat in one process.
