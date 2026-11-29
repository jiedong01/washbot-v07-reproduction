"""Unit tests for C1 arrow FOV stitch math."""

import math

from washbot_bringup.scan_fov_stitch import stitch_arrow_fov, wrap_to_pi


def _full_scan(n=720):
    angle_min = -math.pi
    angle_increment = (2.0 * math.pi) / float(n - 1)
    ranges = []
    for i in range(n):
        th = angle_min + i * angle_increment
        # Encode angle identity in range for checking remap.
        ranges.append(1.0 + (th + math.pi) / (2.0 * math.pi))
    intensities = [float(i) for i in range(n)]
    return ranges, intensities, angle_min, angle_increment


def test_wrap_to_pi():
    assert abs(wrap_to_pi(math.pi) - math.pi) < 1e-9
    assert abs(wrap_to_pi(-math.pi) - (-math.pi)) < 1e-9 or abs(
        wrap_to_pi(-math.pi) - math.pi
    ) < 1e-9
    assert abs(wrap_to_pi(3.0 * math.pi / 2.0) - (-math.pi / 2.0)) < 1e-9


def test_stitch_drops_middle_and_is_contiguous():
    ranges, intensities, amin, ainc = _full_scan(720)
    out_r, out_i, out_min, out_max, out_inc = stitch_arrow_fov(
        ranges, intensities, amin, ainc
    )
    assert len(out_r) == len(out_i)
    assert 350 <= len(out_r) <= 370
    assert abs(out_min + math.pi / 2.0) < 0.02
    assert abs(out_max - math.pi / 2.0) < 0.02
    assert out_inc > 0.0
    for i in range(1, len(out_r)):
        assert out_min + i * out_inc > out_min + (i - 1) * out_inc


def test_stitch_maps_old_pi_to_near_zero():
    """Old θ=π (arrow center) becomes θ'≈0 after -π shift."""
    n = 720
    angle_min = -math.pi
    angle_increment = (2.0 * math.pi) / float(n - 1)
    ranges = [10.0] * n
    best_i = min(
        range(n),
        key=lambda i: abs((angle_min + i * angle_increment) - math.pi),
    )
    ranges[best_i] = 42.0
    out_r, _, out_min, _, out_inc = stitch_arrow_fov(
        ranges, [], angle_min, angle_increment
    )
    idx = out_r.index(42.0)
    theta_p = out_min + idx * out_inc
    assert abs(theta_p) < 0.05


def test_stitch_kept_count_near_half():
    ranges, intensities, amin, ainc = _full_scan(720)
    out_r, _, _, _, _ = stitch_arrow_fov(ranges, intensities, amin, ainc)
    assert 350 <= len(out_r) <= 370
