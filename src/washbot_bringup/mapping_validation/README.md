# mapping validation (washbot_bringup)

Offline mapping/localization contract checks. Launched via `debug.sh` mode 31;
production mapping remains modes 14.4 / 27 / 28.

This package is an isolated, motion-free validation layer around the existing
WashBot mapping and localization implementation. It does not replace
`washbot_bringup`, and it does not own any production parameter.

Safety invariants:

- no base driver or C1 hardware launch;
- no Twist publisher and no `/cmd_vel*` remap;
- Nav2 autostart is always false;
- offline workflows require a non-zero, localhost-only ROS domain;
- map writes reject an existing output prefix;
- cleanup only stops PIDs recorded by this validation workspace.

The CURRENT parameter sources remain:

- `washbot_bringup/config/ekf_localization.yaml`
- `washbot_bringup/config/slam_toolbox_mapping.yaml`
- `washbot_bringup/config/slam_toolbox_localization.yaml`
- `washbot_bringup/config/nav2_params.yaml`
- `washbot_description/urdf/washbot_navigation.urdf.xacro`

See `config/PROFILE_STATUS.md` for CURRENT/LEGACY/EXPERIMENTAL ownership.
