# Known behavior drift (recorded, not corrected)

| Concept | Historical / other behavior | Current behavior/source | This change |
|---|---|---|---|
| 48.1 preferred lateral | 0.175 m in old design | shared policy target 0.200 m | FROZEN |
| Lateral band | 0.15–0.20 m old design | 0.15–0.25 m; trigger 0.145/0.255 | FROZEN |
| Follow implementation | old GeometryController | default Nav2/BT; named geometry legacy retained | FROZEN |
| 48.2 | may be mistaken for 48.1+semantic | legacy vehicle_lidar_follow + semantic capture | FROZEN |
| Speed | 48.1 0.025 m/s | 48.2 0.0375 m/s; driver limits separate | FROZEN |
| Correction | old one-shot description | current bounded incremental adjustment | FROZEN |
| Hard stop presentation | stale 150 mm hint | shell configured 70 mm | FROZEN |
| Dry-run base48 | lacks hardware-profile overlay | real cold start adds motion_only | DETECTED_ONLY |
| Mode26 dry-run | appears nonexecuting | build occurs before its dry-run branch | DETECTED_ONLY; never run for parity |
| Capture interval | mode47 0.5 m | legacy semantic follow config ~0.8 m | FROZEN |

All pre-existing tracked `src/` files are SHA256 frozen, including algorithms, configuration, launch, geometry and safety nodes. The protected VS Code file is separately checked. No gains, endpoint rules, corner radii, wheel priors, EKF configuration or side policies were changed.
