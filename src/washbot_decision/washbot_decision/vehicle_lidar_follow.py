"""Pure logic for side-looking lidar vehicle contour follow (lap 1 mapping).

Geometry (C1 after scan_fov_stitch):
  - LaserScan θ'=0 = lidar arrow = base_link +Y (left, facing the car)
  - +X forward with car on +Y → orbit is counterclockwise (CCW)
  - orbit_side=left, orbit_direction=ccw (fixed; no CW switch)

Phases while FOLLOWING:
  APPROACH    — fixed large-radius left-forward arc toward the car
  STRAIGHTEN  — short yaw-only to center lidar on car once close enough
  FOLLOW      — lateral P + weak bearing CCW orbit
  CORNER_TURN — wall-edge / lateral-jump triggered slow CCW arc until new wall
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Sequence, Tuple

import numpy as np


class FollowState(str, Enum):
    IDLE = 'IDLE'
    WAIT_NFC = 'WAIT_NFC'
    FOLLOWING = 'FOLLOWING'
    COMPLETED = 'COMPLETED'
    ABORTED = 'ABORTED'


class FollowPhase(str, Enum):
    """Sub-phase while state == FOLLOWING."""

    APPROACH = 'APPROACH'
    STRAIGHTEN = 'STRAIGHTEN'
    FOLLOW = 'FOLLOW'
    CORNER_TURN = 'CORNER_TURN'


@dataclass
class FollowConfig:
    target_lateral_m: float = 0.15
    scan_angle_min_rad: float = math.radians(-25.0)
    scan_angle_max_rad: float = math.radians(25.0)
    # Bearing uses near-cluster in a *centered* FOV (not full ±90° nearest).
    bearing_angle_min_rad: float = math.radians(-55.0)
    bearing_angle_max_rad: float = math.radians(55.0)
    bearing_near_band: float = 1.25
    bearing_ema_alpha: float = 0.35
    align_omega_max: float = 0.12  # STRAIGHTEN yaw rate limit
    forward_speed: float = 0.0375
    max_angular_z: float = 0.25
    kp_lateral: float = 1.2
    kp_bearing: float = 0.9
    # FOLLOW: weak bearing lock so lidar stays on the car while CCW orbiting.
    kp_bearing_follow: float = 0.25
    # APPROACH: fixed left-forward curvature (straighter = larger radius).
    approach_speed: float = 0.0375
    approach_radius_m: float = 2.0
    acquire_lateral_m: float = 0.27
    approach_slow_lateral_m: float = 0.45  # start tapering vx as we close in
    min_lateral_m: float = 0.10  # hard standoff: stop + turn away
    straighten_exit_rad: float = math.radians(12.0)
    # Soft FOV keep-in during APPROACH (must not overpower fixed left bend).
    approach_bearing_assist_rad: float = math.radians(35.0)
    corner_turn_enabled: bool = True
    edge_range_jump_m: float = 0.25
    edge_near_min_points: int = 3
    edge_angle_min_rad: float = math.radians(-10.0)
    edge_angle_max_rad: float = math.radians(60.0)
    edge_center_rad: float = math.radians(35.0)
    corner_trigger_jump_m: float = 0.12
    corner_trigger_frames: int = 2
    corner_turn_speed_scale: float = 0.35
    corner_turn_omega: float = 0.06
    kp_edge: float = 0.4
    corner_turn_max_sec: float = 1.0
    corner_reacquire_frames: int = 3
    corner_lost_timeout_sec: float = 1.2
    finish_yaw_rad: float = math.radians(330.0)
    finish_position_tolerance_m: float = 0.5
    lost_target_timeout_sec: float = 0.5
    lateral_percentile: float = 20.0
    orbit_side: str = 'left'
    orbit_direction: str = 'ccw'


@dataclass
class ScanSample:
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Sequence[float]


@dataclass
class FollowSnapshot:
    state: FollowState = FollowState.IDLE
    progress: float = 0.0
    lateral_m: Optional[float] = None
    lateral_valid: bool = False
    bearing_rad: Optional[float] = None
    bearing_valid: bool = False
    edge_angle_rad: Optional[float] = None
    edge_valid: bool = False
    phase: str = ''
    yaw_traveled_rad: float = 0.0
    reason: str = ''


@dataclass
class FollowController:
    config: FollowConfig = field(default_factory=FollowConfig)
    state: FollowState = FollowState.IDLE
    phase: FollowPhase = FollowPhase.APPROACH
    expected_tag_id: str = 'bay_start'
    current_tag_id: str = ''
    motion_allowed: bool = False
    start_xy: Optional[Tuple[float, float]] = None
    last_yaw: Optional[float] = None
    yaw_traveled_rad: float = 0.0
    arc_length_m: float = 0.0
    last_xy: Optional[Tuple[float, float]] = None
    lost_target_elapsed_sec: float = 0.0
    reason: str = ''
    capture_hold: bool = False
    _bearing_filtered: Optional[float] = None
    _prev_lateral_m: Optional[float] = None
    _corner_trigger_streak: int = 0
    _corner_reacquire_streak: int = 0
    _corner_turn_elapsed_sec: float = 0.0
    _last_edge_angle_rad: Optional[float] = None
    _was_near_wall: bool = False

    def snapshot(self) -> FollowSnapshot:
        progress = 0.0
        if self.state == FollowState.COMPLETED:
            progress = 1.0
        elif self.state == FollowState.FOLLOWING:
            progress = max(0.0, min(1.0, self.yaw_traveled_rad / (2.0 * math.pi)))
        phase = ''
        if self.state == FollowState.FOLLOWING:
            phase = self.phase.value
        return FollowSnapshot(
            state=self.state,
            progress=progress,
            yaw_traveled_rad=self.yaw_traveled_rad,
            phase=phase,
            reason=self.reason,
        )

    def nfc_matches(self) -> bool:
        return bool(self.current_tag_id) and self.current_tag_id == self.expected_tag_id

    def request_start(self) -> Tuple[bool, str]:
        if self.state in (FollowState.FOLLOWING, FollowState.WAIT_NFC):
            return False, 'already_active'
        if not self.motion_allowed:
            return False, 'motion_not_allowed'
        self.reason = ''
        if self.nfc_matches():
            self._begin_following()
            return True, 'following'
        self.state = FollowState.WAIT_NFC
        return True, 'wait_nfc'

    def abort(self) -> None:
        self.state = FollowState.ABORTED
        self.reason = 'aborted'
        self.capture_hold = False
        self.phase = FollowPhase.APPROACH
        self._reset_motion_tracking()

    def reset_idle(self) -> None:
        self.state = FollowState.IDLE
        self.reason = ''
        self.capture_hold = False
        self.phase = FollowPhase.APPROACH
        self._reset_motion_tracking()

    def begin_capture_hold(self) -> None:
        if self.state == FollowState.FOLLOWING:
            self.capture_hold = True

    def end_capture_hold(self) -> None:
        self.capture_hold = False

    def _reset_motion_tracking(self) -> None:
        self.start_xy = None
        self.last_yaw = None
        self.last_xy = None
        self.yaw_traveled_rad = 0.0
        self.arc_length_m = 0.0
        self.lost_target_elapsed_sec = 0.0
        self.capture_hold = False
        self._bearing_filtered = None
        self._prev_lateral_m = None
        self._corner_trigger_streak = 0
        self._corner_reacquire_streak = 0
        self._corner_turn_elapsed_sec = 0.0
        self._last_edge_angle_rad = None
        self._was_near_wall = False

    def _begin_following(self) -> None:
        self.state = FollowState.FOLLOWING
        self.phase = FollowPhase.APPROACH
        self.reason = 'approaching_left'
        self.yaw_traveled_rad = 0.0
        self.arc_length_m = 0.0
        self.lost_target_elapsed_sec = 0.0
        self.last_yaw = None
        self.last_xy = None
        self._bearing_filtered = None
        self._prev_lateral_m = None
        self._corner_trigger_streak = 0
        self._corner_reacquire_streak = 0
        self._corner_turn_elapsed_sec = 0.0
        self._last_edge_angle_rad = None
        self._was_near_wall = False

    def update_nfc(self, tag_id: str) -> None:
        self.current_tag_id = str(tag_id or '').strip()
        if self.state == FollowState.WAIT_NFC and self.nfc_matches() and self.motion_allowed:
            self._begin_following()

    def update_motion_allowed(self, allowed: bool) -> None:
        self.motion_allowed = bool(allowed)

    def update_odom(
        self,
        x: float,
        y: float,
        yaw: float,
    ) -> None:
        if self.state != FollowState.FOLLOWING:
            return
        if self.start_xy is None:
            self.start_xy = (float(x), float(y))
            self.last_xy = (float(x), float(y))
            self.last_yaw = float(yaw)
            return
        if self.last_yaw is not None:
            delta = _normalize_angle(float(yaw) - self.last_yaw)
            self.yaw_traveled_rad += abs(delta)
        if self.last_xy is not None:
            dx = float(x) - self.last_xy[0]
            dy = float(y) - self.last_xy[1]
            self.arc_length_m += math.hypot(dx, dy)
        self.last_xy = (float(x), float(y))
        self.last_yaw = float(yaw)

        if self._finish_conditions_met(x, y):
            self.state = FollowState.COMPLETED
            self.reason = 'lap_complete'

    def _finish_conditions_met(self, x: float, y: float) -> bool:
        if self.yaw_traveled_rad < self.config.finish_yaw_rad:
            return False
        if not self.nfc_matches():
            return False
        if self.start_xy is None:
            return False
        dist = math.hypot(float(x) - self.start_xy[0], float(y) - self.start_xy[1])
        return dist <= self.config.finish_position_tolerance_m

    def estimate_lateral_m(self, scan: ScanSample) -> Tuple[Optional[float], bool]:
        cfg = self.config
        values = []
        for index, raw in enumerate(scan.ranges):
            if not math.isfinite(raw):
                continue
            if raw < scan.range_min or raw > scan.range_max:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            if angle < cfg.scan_angle_min_rad or angle > cfg.scan_angle_max_rad:
                continue
            values.append(float(raw))
        if not values:
            return None, False
        lateral = float(np.percentile(values, cfg.lateral_percentile))
        return lateral, True

    def estimate_bearing_rad(
        self, scan: ScanSample
    ) -> Tuple[Optional[float], bool]:
        """Median angle of the near-return cluster in a centered FOV."""
        cfg = self.config
        for amin, amax in (
            (cfg.scan_angle_min_rad, cfg.scan_angle_max_rad),
            (cfg.bearing_angle_min_rad, cfg.bearing_angle_max_rad),
        ):
            samples: list[Tuple[float, float]] = []
            for index, raw in enumerate(scan.ranges):
                if not math.isfinite(raw):
                    continue
                if raw < scan.range_min or raw > scan.range_max:
                    continue
                angle = scan.angle_min + index * scan.angle_increment
                if angle < amin or angle > amax:
                    continue
                samples.append((float(angle), float(raw)))
            if not samples:
                continue
            near = min(r for _a, r in samples)
            band = max(near * cfg.bearing_near_band, near + 0.05)
            cluster = [a for a, r in samples if r <= band]
            if not cluster:
                continue
            return float(np.median(cluster)), True
        return None, False

    def estimate_wall_edge(
        self, scan: ScanSample
    ) -> Tuple[Optional[float], bool]:
        """Detect wall end via largest positive range step in bearing FOV."""
        cfg = self.config
        samples: list[Tuple[float, float]] = []
        for index, raw in enumerate(scan.ranges):
            if not math.isfinite(raw):
                continue
            if raw < scan.range_min or raw > scan.range_max:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            if angle < cfg.bearing_angle_min_rad or angle > cfg.bearing_angle_max_rad:
                continue
            samples.append((float(angle), float(raw)))
        if len(samples) < 2:
            return None, False
        samples.sort(key=lambda item: item[0])

        best_edge_angle: Optional[float] = None
        best_jump = 0.0
        for index in range(len(samples) - 1):
            angle0, range0 = samples[index]
            angle1, range1 = samples[index + 1]
            jump = range1 - range0
            if jump < cfg.edge_range_jump_m:
                continue
            near_count = sum(
                1 for _angle, dist in samples[: index + 1] if dist <= range0 + 0.05
            )
            if near_count < cfg.edge_near_min_points:
                continue
            edge_angle = 0.5 * (angle0 + angle1)
            if edge_angle < cfg.edge_angle_min_rad or edge_angle > cfg.edge_angle_max_rad:
                continue
            if jump > best_jump:
                best_jump = jump
                best_edge_angle = edge_angle
        if best_edge_angle is None:
            return None, False
        return float(best_edge_angle), True

    def _filter_bearing(
        self, bearing_rad: Optional[float], valid: bool
    ) -> Tuple[Optional[float], bool]:
        if not valid or bearing_rad is None:
            return None, False
        alpha = _clamp(self.config.bearing_ema_alpha, 0.05, 1.0)
        if self._bearing_filtered is None:
            self._bearing_filtered = float(bearing_rad)
        else:
            self._bearing_filtered = (
                (1.0 - alpha) * self._bearing_filtered
                + alpha * float(bearing_rad)
            )
        return self._bearing_filtered, True

    def _acquire_close_enough(self, lateral_m: float) -> bool:
        return float(lateral_m) <= self.config.acquire_lateral_m

    def _too_close(self, lateral_m: float) -> bool:
        return float(lateral_m) < self.config.min_lateral_m

    def _bearing_centered(self, bearing_rad: Optional[float], valid: bool) -> bool:
        if not valid or bearing_rad is None:
            return False
        return abs(float(bearing_rad)) <= self.config.straighten_exit_rad

    def _check_corner_trigger(
        self,
        *,
        lateral_valid: bool,
        lateral_m: Optional[float],
        edge_valid: bool,
        edge_angle_rad: Optional[float],
    ) -> bool:
        cfg = self.config
        if not cfg.corner_turn_enabled:
            return False
        if lateral_valid and lateral_m is not None and self._too_close(float(lateral_m)):
            return False

        edge_trigger = (
            edge_valid
            and edge_angle_rad is not None
            and abs(float(edge_angle_rad)) <= cfg.edge_center_rad
        )
        lat_jump = False
        if lateral_valid and lateral_m is not None:
            lat = float(lateral_m)
            if lat <= cfg.target_lateral_m + 0.05:
                self._was_near_wall = True
            elif self._was_near_wall:
                lat_jump = lat - cfg.target_lateral_m >= cfg.corner_trigger_jump_m
        return edge_trigger or lat_jump

    def _enter_corner_turn(self, edge_angle_rad: Optional[float]) -> None:
        self.phase = FollowPhase.CORNER_TURN
        self.reason = 'corner_turn'
        self._corner_turn_elapsed_sec = 0.0
        self._corner_reacquire_streak = 0
        self._corner_trigger_streak = 0
        self._was_near_wall = False
        if edge_angle_rad is not None:
            self._last_edge_angle_rad = float(edge_angle_rad)

    def _cmd_standoff(
        self,
        lateral_m: float,
        snap: FollowSnapshot,
    ) -> Tuple[float, float, FollowSnapshot]:
        """Stop and yaw away from left wall when inside min_lateral."""
        cfg = self.config
        # Left-side wall: turn right (-ω) to increase lateral.
        error = float(lateral_m) - cfg.target_lateral_m  # negative when too close
        omega = _clamp(
            cfg.kp_lateral * error,
            -cfg.max_angular_z,
            -0.05,  # always at least a little away
        )
        self.reason = 'standoff'
        snap.reason = 'standoff'
        snap.phase = self.phase.value
        return 0.0, omega, snap

    def _update_phase(
        self,
        *,
        lateral_valid: bool,
        lateral_m: Optional[float],
        bearing_valid: bool,
        bearing_rad: Optional[float],
        edge_valid: bool,
        edge_angle_rad: Optional[float],
        dt_sec: float,
    ) -> None:
        cfg = self.config
        if self.phase == FollowPhase.CORNER_TURN:
            self._corner_turn_elapsed_sec += max(0.0, dt_sec)
            if (
                lateral_valid
                and lateral_m is not None
                and self._acquire_close_enough(float(lateral_m))
            ):
                self._corner_reacquire_streak += 1
                if self._corner_reacquire_streak >= cfg.corner_reacquire_frames:
                    self.phase = FollowPhase.FOLLOW
                    self.reason = 'following_ccw'
                    self._corner_trigger_streak = 0
            else:
                self._corner_reacquire_streak = 0
            if self._corner_turn_elapsed_sec > cfg.corner_turn_max_sec:
                self.phase = FollowPhase.APPROACH
                self.reason = 'approaching_left'
            return

        if self.phase == FollowPhase.APPROACH:
            if lateral_valid and lateral_m is not None and self._acquire_close_enough(
                float(lateral_m)
            ):
                if self._bearing_centered(bearing_rad, bearing_valid):
                    self.phase = FollowPhase.FOLLOW
                    self.reason = 'following_ccw'
                else:
                    self.phase = FollowPhase.STRAIGHTEN
                    self.reason = 'straightening'
            return

        if self.phase == FollowPhase.STRAIGHTEN:
            if not lateral_valid:
                self.phase = FollowPhase.APPROACH
                self.reason = 'approaching_left'
                return
            if self._too_close(float(lateral_m)):
                # Prefer FOLLOW standoff rather than yaw-only while crushing in.
                self.phase = FollowPhase.FOLLOW
                self.reason = 'following_ccw'
                return
            if self._bearing_centered(bearing_rad, bearing_valid):
                self.phase = FollowPhase.FOLLOW
                self.reason = 'following_ccw'
            return

        # FOLLOW
        if self._check_corner_trigger(
            lateral_valid=lateral_valid,
            lateral_m=lateral_m,
            edge_valid=edge_valid,
            edge_angle_rad=edge_angle_rad,
        ):
            self._corner_trigger_streak += 1
            if self._corner_trigger_streak >= cfg.corner_trigger_frames:
                self._enter_corner_turn(edge_angle_rad)
            return
        self._corner_trigger_streak = 0
        if not lateral_valid:
            self.phase = FollowPhase.APPROACH
            self.reason = 'approaching_left'

    def _cmd_approach(
        self,
        bearing_rad: Optional[float],
        bearing_valid: bool,
        snap: FollowSnapshot,
        *,
        lateral_m: Optional[float] = None,
        lateral_valid: bool = False,
    ) -> Tuple[float, float, FollowSnapshot]:
        cfg = self.config
        if lateral_valid and lateral_m is not None and self._too_close(float(lateral_m)):
            return self._cmd_standoff(float(lateral_m), snap)

        v = float(cfg.approach_speed)
        radius = max(float(cfg.approach_radius_m), 1e-3)
        omega_nom = abs(v) / radius  # +ω = left / CCW
        omega = omega_nom

        if lateral_valid and lateral_m is not None:
            lat = float(lateral_m)
            # Taper forward speed as we close; never charge the last centimeters.
            if lat <= cfg.target_lateral_m:
                v = 0.0
                # Already at/inside target: prefer acquire transition next tick;
                # keep a tiny left bend only if still outside min.
                omega = 0.0
            elif lat < cfg.approach_slow_lateral_m:
                span = max(
                    cfg.approach_slow_lateral_m - cfg.target_lateral_m, 1e-3
                )
                scale = (lat - cfg.target_lateral_m) / span
                scale = _clamp(scale, 0.12, 1.0)
                v *= scale
                omega = abs(v) / radius

        # Soft FOV assist: only when car bearing is large; never overpower bend.
        if bearing_valid and bearing_rad is not None and v > 1e-6:
            if abs(float(bearing_rad)) > cfg.approach_bearing_assist_rad:
                assist = -cfg.kp_bearing * float(bearing_rad)
                assist = _clamp(assist, -0.3 * omega_nom, 0.3 * omega_nom)
                omega = omega + assist
        omega = _clamp(omega, 0.0, cfg.max_angular_z)
        self.reason = 'approaching_left'
        snap.reason = 'approaching_left'
        snap.phase = self.phase.value
        return v, omega, snap

    def _cmd_straighten(
        self,
        bearing_rad: Optional[float],
        bearing_valid: bool,
        snap: FollowSnapshot,
        *,
        lateral_m: Optional[float] = None,
        lateral_valid: bool = False,
    ) -> Tuple[float, float, FollowSnapshot]:
        cfg = self.config
        if lateral_valid and lateral_m is not None and self._too_close(float(lateral_m)):
            return self._cmd_standoff(float(lateral_m), snap)
        self.reason = 'straightening'
        snap.reason = 'straightening'
        snap.phase = self.phase.value
        if not bearing_valid or bearing_rad is None:
            return 0.0, 0.0, snap
        if abs(float(bearing_rad)) <= cfg.straighten_exit_rad:
            return 0.0, 0.0, snap
        omega = _clamp(
            -cfg.kp_bearing * float(bearing_rad),
            -cfg.align_omega_max,
            cfg.align_omega_max,
        )
        return 0.0, omega, snap

    def _cmd_follow(
        self,
        lateral_m: float,
        bearing_rad: Optional[float],
        bearing_valid: bool,
        snap: FollowSnapshot,
    ) -> Tuple[float, float, FollowSnapshot]:
        cfg = self.config
        if self._too_close(lateral_m):
            return self._cmd_standoff(lateral_m, snap)

        error = float(lateral_m) - cfg.target_lateral_m
        omega_lat = cfg.kp_lateral * error
        omega_bear = 0.0
        if bearing_valid and bearing_rad is not None:
            omega_bear = -cfg.kp_bearing_follow * float(bearing_rad)
        v = cfg.forward_speed
        if error < 0.0:
            # Inside target standoff: crawl or stop while steering out.
            v *= _clamp(1.0 + error / max(cfg.target_lateral_m, 1e-3), 0.0, 0.5)
        omega = _clamp(
            omega_lat + omega_bear,
            -cfg.max_angular_z,
            cfg.max_angular_z,
        )
        self.reason = 'following_ccw'
        snap.reason = 'following_ccw'
        snap.phase = self.phase.value
        return v, omega, snap

    def _cmd_corner_turn(
        self,
        edge_angle_rad: Optional[float],
        edge_valid: bool,
        snap: FollowSnapshot,
        *,
        lateral_m: Optional[float] = None,
        lateral_valid: bool = False,
    ) -> Tuple[float, float, FollowSnapshot]:
        cfg = self.config
        if lateral_valid and lateral_m is not None and self._too_close(float(lateral_m)):
            return self._cmd_standoff(float(lateral_m), snap)

        v = cfg.forward_speed * cfg.corner_turn_speed_scale
        omega = cfg.corner_turn_omega
        if edge_valid and edge_angle_rad is not None:
            assist = cfg.kp_edge * float(edge_angle_rad)
            assist = _clamp(
                assist,
                -0.3 * cfg.corner_turn_omega,
                0.3 * cfg.corner_turn_omega,
            )
            omega += assist
        elif self._last_edge_angle_rad is not None:
            assist = cfg.kp_edge * float(self._last_edge_angle_rad)
            assist = _clamp(
                assist,
                -0.3 * cfg.corner_turn_omega,
                0.3 * cfg.corner_turn_omega,
            )
            omega += assist
        omega = _clamp(
            omega,
            cfg.corner_turn_omega * 0.5,
            cfg.max_angular_z,
        )
        self.reason = 'corner_turn'
        snap.reason = 'corner_turn'
        snap.phase = self.phase.value
        return v, omega, snap

    def compute_cmd(
        self,
        scan: Optional[ScanSample],
        dt_sec: float,
    ) -> Tuple[float, float, FollowSnapshot]:
        snap = self.snapshot()
        if self.state == FollowState.WAIT_NFC:
            if self.nfc_matches() and self.motion_allowed:
                self._begin_following()
            snap = self.snapshot()
            return 0.0, 0.0, snap
        if self.state != FollowState.FOLLOWING:
            return 0.0, 0.0, snap

        if not self.motion_allowed:
            self.state = FollowState.ABORTED
            self.reason = 'motion_not_allowed'
            self.capture_hold = False
            return 0.0, 0.0, self.snapshot()

        lateral_m = None
        lateral_valid = False
        bearing_raw = None
        bearing_raw_valid = False
        edge_angle_rad = None
        edge_valid = False
        if scan is not None:
            lateral_m, lateral_valid = self.estimate_lateral_m(scan)
            bearing_raw, bearing_raw_valid = self.estimate_bearing_rad(scan)
            edge_angle_rad, edge_valid = self.estimate_wall_edge(scan)
        bearing_rad, bearing_valid = self._filter_bearing(
            bearing_raw, bearing_raw_valid
        )
        if edge_valid and edge_angle_rad is not None:
            self._last_edge_angle_rad = float(edge_angle_rad)

        snap.lateral_m = lateral_m
        snap.lateral_valid = lateral_valid
        snap.bearing_rad = bearing_rad
        snap.bearing_valid = bearing_valid
        snap.edge_angle_rad = edge_angle_rad
        snap.edge_valid = edge_valid

        if self.capture_hold:
            snap.progress = max(
                0.0, min(1.0, self.yaw_traveled_rad / (2.0 * math.pi))
            )
            snap.phase = self.phase.value
            snap.reason = 'capture_hold'
            return 0.0, 0.0, snap

        cfg = self.config
        in_corner = self.phase == FollowPhase.CORNER_TURN
        fully_lost = not bearing_valid and not lateral_valid
        if fully_lost:
            if not (in_corner and edge_valid):
                self.lost_target_elapsed_sec += max(0.0, dt_sec)
            timeout = (
                cfg.corner_lost_timeout_sec
                if in_corner
                else cfg.lost_target_timeout_sec
            )
            if self.lost_target_elapsed_sec > timeout:
                self.state = FollowState.ABORTED
                self.reason = 'lost_target'
                return 0.0, 0.0, self.snapshot()
            if in_corner:
                snap.progress = max(
                    0.0, min(1.0, self.yaw_traveled_rad / (2.0 * math.pi))
                )
                self._corner_turn_elapsed_sec += max(0.0, dt_sec)
                if self._corner_turn_elapsed_sec > cfg.corner_turn_max_sec:
                    self.phase = FollowPhase.APPROACH
                    self.reason = 'approaching_left'
                    return self._cmd_approach(
                        None, False, snap, lateral_m=None, lateral_valid=False
                    )
                return self._cmd_corner_turn(
                    edge_angle_rad,
                    edge_valid,
                    snap,
                    lateral_m=lateral_m,
                    lateral_valid=lateral_valid,
                )
            if self.phase != FollowPhase.APPROACH:
                self.phase = FollowPhase.APPROACH
            snap.progress = max(
                0.0, min(1.0, self.yaw_traveled_rad / (2.0 * math.pi))
            )
            return self._cmd_approach(
                None, False, snap, lateral_m=None, lateral_valid=False
            )

        self.lost_target_elapsed_sec = 0.0
        self._update_phase(
            lateral_valid=lateral_valid,
            lateral_m=lateral_m,
            bearing_valid=bearing_valid,
            bearing_rad=bearing_rad,
            edge_valid=edge_valid,
            edge_angle_rad=edge_angle_rad,
            dt_sec=dt_sec,
        )

        if lateral_valid and lateral_m is not None:
            self._prev_lateral_m = float(lateral_m)

        snap.phase = self.phase.value
        snap.progress = max(
            0.0, min(1.0, self.yaw_traveled_rad / (2.0 * math.pi))
        )

        if self.phase == FollowPhase.APPROACH:
            return self._cmd_approach(
                bearing_rad,
                bearing_valid,
                snap,
                lateral_m=lateral_m,
                lateral_valid=lateral_valid,
            )
        if self.phase == FollowPhase.STRAIGHTEN:
            return self._cmd_straighten(
                bearing_rad,
                bearing_valid,
                snap,
                lateral_m=lateral_m,
                lateral_valid=lateral_valid,
            )
        if self.phase == FollowPhase.CORNER_TURN:
            return self._cmd_corner_turn(
                edge_angle_rad,
                edge_valid,
                snap,
                lateral_m=lateral_m,
                lateral_valid=lateral_valid,
            )

        # FOLLOW — lateral must be valid (else phase already fell back).
        if not lateral_valid or lateral_m is None:
            self.phase = FollowPhase.APPROACH
            return self._cmd_approach(
                bearing_rad,
                bearing_valid,
                snap,
                lateral_m=None,
                lateral_valid=False,
            )
        return self._cmd_follow(
            float(lateral_m), bearing_rad, bearing_valid, snap
        )

    def capture_due(self, interval_m: float) -> bool:
        if interval_m <= 0.0 or self.state != FollowState.FOLLOWING:
            return False
        return self.arc_length_m >= interval_m

    def mark_capture(self, interval_m: float) -> None:
        if interval_m > 0.0:
            self.arc_length_m = max(0.0, self.arc_length_m - interval_m)


def scan_from_arrays(
    *,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    ranges: Sequence[float],
) -> ScanSample:
    return ScanSample(
        angle_min=float(angle_min),
        angle_increment=float(angle_increment),
        range_min=float(range_min),
        range_max=float(range_max),
        ranges=ranges,
    )


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))
