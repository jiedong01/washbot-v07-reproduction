"""Read-only command-chain diagnostics and bounded TURN progress observation."""
import math


class TurnWatch:
    def __init__(self):
        self.key = None
        self.since = None
        self.yaw = 0.
        self.progress_deg = 0.
        self.elapsed = 0.

    def reset(self):
        self.__init__()

    def update(self, key, now, yaw, error, requested, output, applied, actual, cfg):
        # A zero command outside completion tolerance must not leave TURN stuck,
        # even inside the wider motion-stall diagnostic error band.
        suppressed = abs(requested) <= 1e-6 or abs(output) <= 1e-6
        if (abs(error) <= cfg.turn_tolerance or
                abs(math.degrees(error)) <= cfg.turn_stall_min_error_deg and not suppressed):
            self.reset()
            return ''
        if self.key != key or self.since is None:
            self.key, self.since, self.yaw = key, now, yaw
        self.progress_deg = abs(math.degrees(math.atan2(math.sin(yaw-self.yaw), math.cos(yaw-self.yaw))))
        self.elapsed = max(0., now-self.since)
        if self.progress_deg >= cfg.turn_stall_min_yaw_progress_deg:
            self.since, self.yaw = now, yaw
            self.elapsed = 0.
            return ''
        if self.elapsed < cfg.turn_stall_detect_s:
            return ''
        if abs(requested) <= 1e-6 or abs(output) <= 1e-6:
            return 'turn_command_suppressed'
        if applied is None or actual is None:
            return 'turn_feedback_unavailable'
        if abs(actual) <= cfg.stopped_w:
            return 'turn_motion_stalled'
        return 'turn_odom_stalled'  # Actual rotating but EKF yaw not progressing: do not blame motor.


def command_stage(requested, output, applied, actual, stopped_w):
    if abs(requested) <= 1e-6:
        return 'B_controller_command_zero'
    if abs(output) <= 1e-6:
        return 'C_adapter_output_zero'
    if applied is None or actual is None:
        return 'UNKNOWN_base_feedback_unavailable'
    if abs(applied) <= 1e-6:
        return 'D_base_applied_zero'
    if abs(actual) <= stopped_w:
        return 'E_actual_near_zero'
    return 'F_odom_yaw_not_progressing'
