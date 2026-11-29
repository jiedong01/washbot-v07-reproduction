#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS-independent caster-wheel slip trust scheduling for EKF covariances."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Optional, Sequence


class TrustRegime(IntEnum):
    """Measurement-trust regime published to diagnostics."""

    STEADY = 0
    MANEUVER = 1
    BUMP = 2


@dataclass(frozen=True)
class TrustScales:
    """Multiplicative covariance scales applied to source messages."""

    odom_linear: float = 1.0
    odom_angular: float = 1.0
    imu_gyro: float = 1.0


@dataclass(frozen=True)
class TrustConfig:
    """Thresholds and hold times for regime detection."""

    wz_turn_enter: float = 0.05
    wz_turn_exit: float = 0.03
    vx_sign_flip_wz_eps: float = 0.02
    cmd_vx_error: float = 0.08
    cmd_wz_error: float = 0.08
    a_bump: float = 2.0
    jerk_xy: float = 15.0
    maneuver_hold_sec: float = 0.8
    bump_hold_sec: float = 0.4
    odom_maneuver_linear_scale: float = 4.0
    odom_maneuver_angular_scale: float = 10.0
    imu_steady_scale: float = 15.0
    bump_odom_scale: float = 20.0
    bump_imu_scale: float = 20.0
    gravity_m_s2: float = 9.81

    def __post_init__(self) -> None:
        if self.wz_turn_enter <= 0.0 or self.wz_turn_exit < 0.0:
            raise ValueError("wz turn thresholds must be non-negative")
        if self.wz_turn_exit > self.wz_turn_enter:
            raise ValueError("wz_turn_exit must be <= wz_turn_enter")
        for name in (
            "maneuver_hold_sec",
            "bump_hold_sec",
            "odom_maneuver_linear_scale",
            "odom_maneuver_angular_scale",
            "imu_steady_scale",
            "bump_odom_scale",
            "bump_imu_scale",
        ):
            if float(getattr(self, name)) <= 0.0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class TrustDecision:
    """One scheduler tick result."""

    regime: TrustRegime
    scales: TrustScales
    maneuver_reason: str = ""
    bump_reason: str = ""


def _sign(value: float, eps: float = 1e-9) -> int:
    if value > eps:
        return 1
    if value < -eps:
        return -1
    return 0


def scale_diag(values: Sequence[float], indices: Sequence[int], scale: float) -> list:
    """Scale selected diagonal entries; leave unavailable (-1) markers alone."""
    out = [float(v) for v in values]
    if not out:
        return out
    if out[0] == -1.0:
        return out
    for index in indices:
        if index < 0 or index >= len(out):
            continue
        if out[index] < 0.0:
            continue
        out[index] = float(out[index]) * float(scale)
    return out


class OdomTrustScheduler:
    """Detect STEADY / MANEUVER / BUMP and emit covariance scales."""

    def __init__(self, config: Optional[TrustConfig] = None) -> None:
        self.config = config or TrustConfig()
        self._prev_vx: Optional[float] = None
        self._prev_wz: Optional[float] = None
        self._prev_ax: Optional[float] = None
        self._prev_ay: Optional[float] = None
        self._prev_t: Optional[float] = None
        self._turning = False
        self._maneuver_until = 0.0
        self._bump_until = 0.0
        self._last_maneuver_reason = ""
        self._last_bump_reason = ""

    def scales_for(self, regime: TrustRegime) -> TrustScales:
        cfg = self.config
        if regime == TrustRegime.BUMP:
            return TrustScales(
                odom_linear=cfg.bump_odom_scale,
                odom_angular=cfg.bump_odom_scale,
                imu_gyro=cfg.bump_imu_scale,
            )
        if regime == TrustRegime.MANEUVER:
            return TrustScales(
                odom_linear=cfg.odom_maneuver_linear_scale,
                odom_angular=cfg.odom_maneuver_angular_scale,
                imu_gyro=1.0,
            )
        return TrustScales(
            odom_linear=1.0,
            odom_angular=1.0,
            imu_gyro=cfg.imu_steady_scale,
        )

    def update(
        self,
        now: float,
        *,
        vx: float,
        wz: float,
        cmd_vx: Optional[float] = None,
        cmd_wz: Optional[float] = None,
        ax: Optional[float] = None,
        ay: Optional[float] = None,
        az: Optional[float] = None,
    ) -> TrustDecision:
        cfg = self.config
        maneuver_hit = False
        maneuver_reason = ""
        bump_hit = False
        bump_reason = ""

        abs_wz = abs(wz)
        if not self._turning and abs_wz >= cfg.wz_turn_enter:
            self._turning = True
            maneuver_hit = True
            maneuver_reason = "wz_enter"
        elif self._turning and abs_wz <= cfg.wz_turn_exit:
            self._turning = False
            maneuver_hit = True
            maneuver_reason = "wz_exit"

        if self._prev_wz is not None:
            prev_s = _sign(self._prev_wz)
            cur_s = _sign(wz)
            if prev_s != 0 and cur_s != 0 and prev_s != cur_s:
                maneuver_hit = True
                maneuver_reason = "wz_sign_flip"
        if self._prev_vx is not None and abs_wz >= cfg.vx_sign_flip_wz_eps:
            prev_s = _sign(self._prev_vx)
            cur_s = _sign(vx)
            if prev_s != 0 and cur_s != 0 and prev_s != cur_s:
                maneuver_hit = True
                maneuver_reason = "vx_sign_flip_while_turning"

        if cmd_vx is not None and abs(cmd_vx - vx) >= cfg.cmd_vx_error:
            maneuver_hit = True
            maneuver_reason = "cmd_vx_mismatch"
        if cmd_wz is not None and abs(cmd_wz - wz) >= cfg.cmd_wz_error:
            maneuver_hit = True
            maneuver_reason = "cmd_wz_mismatch"

        if az is not None and abs(az - cfg.gravity_m_s2) >= cfg.a_bump:
            bump_hit = True
            bump_reason = "az_spike"
        if (
            ax is not None
            and ay is not None
            and self._prev_ax is not None
            and self._prev_ay is not None
            and self._prev_t is not None
        ):
            dt = now - self._prev_t
            if dt > 1e-4:
                jx = (ax - self._prev_ax) / dt
                jy = (ay - self._prev_ay) / dt
                if (jx * jx + jy * jy) ** 0.5 >= cfg.jerk_xy:
                    bump_hit = True
                    bump_reason = "jerk_xy"

        if maneuver_hit:
            self._maneuver_until = max(
                self._maneuver_until, now + cfg.maneuver_hold_sec
            )
            self._last_maneuver_reason = maneuver_reason
        if bump_hit:
            self._bump_until = max(self._bump_until, now + cfg.bump_hold_sec)
            self._last_bump_reason = bump_reason

        if now < self._bump_until:
            regime = TrustRegime.BUMP
        elif now < self._maneuver_until:
            regime = TrustRegime.MANEUVER
        else:
            regime = TrustRegime.STEADY

        self._prev_vx = vx
        self._prev_wz = wz
        if ax is not None:
            self._prev_ax = ax
        if ay is not None:
            self._prev_ay = ay
        self._prev_t = now

        return TrustDecision(
            regime=regime,
            scales=self.scales_for(regime),
            maneuver_reason=self._last_maneuver_reason if regime != TrustRegime.STEADY else "",
            bump_reason=self._last_bump_reason if regime == TrustRegime.BUMP else "",
        )


def run_self_test() -> None:
    """Offline assertions for transition, reverse, and bump scaling."""
    sched = OdomTrustScheduler()
    # Steady straight.
    d0 = sched.update(0.0, vx=0.05, wz=0.0, cmd_vx=0.05, cmd_wz=0.0, ax=0.0, ay=0.0, az=9.81)
    assert d0.regime == TrustRegime.STEADY
    assert d0.scales.imu_gyro > 1.0
    assert d0.scales.odom_angular == 1.0

    # Enter turn.
    d1 = sched.update(0.1, vx=0.05, wz=0.10, cmd_vx=0.05, cmd_wz=0.10, ax=0.0, ay=0.0, az=9.81)
    assert d1.regime == TrustRegime.MANEUVER
    assert d1.scales.odom_angular > 1.0
    assert d1.scales.imu_gyro == 1.0

    # Still held after wz settles briefly? hold window.
    d2 = sched.update(0.2, vx=0.05, wz=0.10, cmd_vx=0.05, cmd_wz=0.10, ax=0.0, ay=0.0, az=9.81)
    assert d2.regime == TrustRegime.MANEUVER

    # After hold expires while still turning continuously without new edge:
    # still turning but no new edge — remain STEADY once hold ends unless
    # exit/enter fires. Force time past hold with constant wz (no new event).
    d3 = sched.update(2.0, vx=0.05, wz=0.10, cmd_vx=0.05, cmd_wz=0.10, ax=0.0, ay=0.0, az=9.81)
    assert d3.regime == TrustRegime.STEADY
    assert d3.scales.imu_gyro > 1.0

    # Exit turn edge.
    d4 = sched.update(2.1, vx=0.05, wz=0.0, cmd_vx=0.05, cmd_wz=0.0, ax=0.0, ay=0.0, az=9.81)
    assert d4.regime == TrustRegime.MANEUVER

    # Sign flip while turning.
    sched2 = OdomTrustScheduler()
    sched2.update(0.0, vx=0.05, wz=0.10, cmd_vx=0.05, cmd_wz=0.10)
    d5 = sched2.update(0.1, vx=0.05, wz=-0.10, cmd_vx=0.05, cmd_wz=-0.10)
    assert d5.regime == TrustRegime.MANEUVER
    assert "sign" in d5.maneuver_reason or d5.maneuver_reason == "wz_sign_flip"

    # Bump dominates.
    sched3 = OdomTrustScheduler()
    d6 = sched3.update(0.0, vx=0.05, wz=0.0, ax=0.0, ay=0.0, az=9.81)
    d7 = sched3.update(0.05, vx=0.05, wz=0.0, ax=5.0, ay=0.0, az=9.81)
    assert d7.regime == TrustRegime.BUMP
    assert d7.scales.imu_gyro >= 20.0
    assert d7.scales.odom_angular >= 20.0

    # Covariance scaling preserves unavailable.
    unavailable = scale_diag([-1.0] + [0.0] * 8, (0, 4, 8), 10.0)
    assert unavailable[0] == -1.0
    scaled = scale_diag([1e-6, 0.0, 0.0, 0.0, 1e-6, 0.0, 0.0, 0.0, 2e-4], (8,), 15.0)
    assert abs(scaled[8] - 3e-3) < 1e-12

    print("[PASS] odom_trust self-test")


if __name__ == "__main__":
    run_self_test()
