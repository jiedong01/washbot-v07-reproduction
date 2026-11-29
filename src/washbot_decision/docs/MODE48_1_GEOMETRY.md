# Mode 48.1 local geometry controller

> Historical design record, superseded for the default Nav2 profile. Distance
> targets, bands, fixed-radius discussion and entrance descriptions below are
> not current operating instructions. See `VEHICLE_SIDE_POLICY.md` and the
> shared `vehicle_side_policy.json` for current policy. Legacy execution remains
> available through `48.1-legacy`, with the shared distance defaults.

Only `debug.sh 48.1` selects `follow_controller_profile:=mode48_1_geometry`.
The launch default is `legacy`; 48.2 (semantic) and 48.3 (export) retain their
previous path. Geometry plus semantic capture is rejected. The existing dirty
legacy follow code/configuration is deliberately preserved.

## Geometry and states

`INITIAL_FIT -> FOLLOW -> ADJUST_STOP/FIT_BEFORE -> TURN -> MOVE -> TURN_BACK
-> ADJUST_STOP_AFTER/FIT_VERIFY -> FOLLOW`.

`FOLLOW -> EDGE_CANDIDATE -> EDGE_CONFIRMED -> APPROACH_EDGE -> EDGE_STOP
-> CORNER_ARC -> NEW_FACE_FIT -> FOLLOW/ADJUST_STOP`.

RANSAC/TLS fits a continuous local side segment, reports perpendicular lidar
distance, tangent, inlier count/ratio, residual and span. FOLLOW has no distance
term within the inclusive 0.15–0.20 m band. Tangent correction relative to the
heading at the last accepted stopped scan is clamped to ±5 degrees, including
the first FOLLOW command (a large fitted tangent cannot bypass this cap).
Target 0.175 m is only
used to restore an out-of-band distance. At rest, a newer scan supplies
delta=d−0.175, alpha=atan(abs(delta)/L), s=hypot(L,delta). The frozen world
heading is scan_odom_yaw+tangent+sign(delta)*alpha. Odom executes turn, travel,
and turn back. One retry is permitted; further failure latches STOP.

Endpoint evidence needs finite farther returns throughout at least 10 cm of
expected continuation, supported local structure before the endpoint, no
nearby line reappearance, at least three distinct scan timestamps, 1.5 cm of
robot advance and stable odom coordinates. Missing/Inf/occluded beams are
unknown, never free-space evidence. A visible wheel-arch continuation cancels
the candidate. A sufficiently long completely unobservable body continuation
cannot be semantically disambiguated by this local 2D algorithm; it must not be
represented as a proven vehicle corner. Confirmation is conservative but still
requires physical validation. The confirmed world endpoint is frozen; odom
along-track error controls side alignment. New evidence is checked through
the final stop before arcing.

The CCW arc requests omega=v/0.375, validates radius/center tracking and ends
on signed EKF yaw progress +90 degrees (0.5 degree stopping tolerance). Time is
only an abnormal timeout. All errors latch; an explicit new start is required.

## Existing-coordinate evidence and unresolved physical conflict

`washbot_bringup/scan_fov_stitch.py` documents the measured C1 mount, removes
the obscured raw half and remaps the useful half to approximately [-90,+90]
degrees. The navigation URDF sets rplidar_link yaw=+90 degrees: zero is left,
negative is left-front, positive is left-rear. The adapter validates the actual
incoming frame, increment and FOV. This delivery did not start the sensor stack
or measure a live scan; the source-derived directions require bench acceptance.
The stitcher reorders beams, so its per-ray timing is not used for deskew. The
scan header is synchronized to existing odom with a bounded 80 ms allowance;
this approximation is only intended for the configured low speeds.

The URDF places the lidar at y=0.1515 m from the chassis center, whereas the
specified chassis equivalent radius is 0.20 m. At d=0.175 m the actual center
distance is 0.3265 m, NOT the requested arc radius 0.375 m. These cannot both
describe an immediately tangent arc at the aligned endpoint. The implementation
does not change the requested algorithm or invent a mount transform: it stops
with `arc_entry_geometry_mismatch` if center/radius geometry differs by >2 cm.
With the current URDF this will normally block the first corner. Before a real
lap, measure the physical mount and resolve this design conflict explicitly;
do not merely increase the tolerance or pretend lidar_y is 0.20 m.

## Safety and preserved chains

The adapter subscribes to existing `/odom`, `/scan`, the existing 48 allow topic
and `/base/link_state`. Monotonic receipt leases plus sensor header checks stop
stale/backwards/invalid data. Duplicates do not refresh a lease. Odom frame,
quaternion, finiteness and jump checks precede action and legacy lap tracking.
Protocol5 communication/rearm/inhibit, measured base/ultrasound freshness and
odom/IMU/ultrasound availability are required. The original backend watchdog,
ultrasound hard stop, fault and Twist limiting remain authoritative and unchanged.
All action states retain fresh-scan validity and close-obstacle monitoring even
when lidar trajectory updates are frozen. Scan coverage is only the existing
side half; this is not a full swept-volume collision detector.

The existing wheel+IMU EKF launch and `/odom` are untouched. Legacy NFC, progress,
lap completion and envelope export remain reused. Session restart clears only
controller bookkeeping, never odometry. The original lap rule still sums
absolute yaw, accepts the cached NFC tag and a 0.5 m return tolerance; it is
preserved rather than upgraded in this scoped change. Consequently it is not a
new geometric proof of exactly one lap. Diagnostics: `/workbay_mapping/geometry`.

## Software validation and future physical acceptance

Build `washbot_decision` and `washbot_bringup`; run geometry core/adapter tests,
legacy follow and mapping-safety regressions; check `bash -n debug.sh` and launch
conditions. Adapter tests use mocked publishers, no Node initialization or DDS.
No real cmd_vel, motion start, odometry reset, commit or push is part of this work.

Future operator steps: resolve/calibrate the radius-versus-mount conflict; check
actual FOV/signs and known distances with the chassis safely supported; verify
stale scan/odom, revoked allow and ultrasound/fault stop cases in a controlled
bench setup; inspect endpoint evidence on real wheel arches and occlusions;
only then authorize low-speed distance recovery, endpoint approach and a single
90-degree corner in a clear area with an accessible emergency stop. Verify
48.2/48.3 separately without changing their profiles.
