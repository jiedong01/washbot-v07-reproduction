#!/usr/bin/env python3

import importlib.util
import pathlib
import sys

import pytest


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "simple_chassis_teleop.py"
)
SPEC = importlib.util.spec_from_file_location("simple_chassis_teleop", MODULE_PATH)
teleop = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = teleop
SPEC.loader.exec_module(teleop)

STEP_VX = 0.05
STEP_WZ = 0.10
MAX_VX = 0.20
MAX_WZ = 0.40


def tap(vx, wz, key):
    return teleop.apply_wasd_tap(
        vx, wz, key, STEP_VX, STEP_WZ, MAX_VX, MAX_WZ
    )


def test_w_accumulates_forward():
    vx, wz, action = tap(0.0, 0.0, "w")
    assert action is None
    assert vx == pytest.approx(STEP_VX)
    assert wz == pytest.approx(0.0)
    vx, wz, action = tap(vx, wz, "W")
    assert action is None
    assert vx == pytest.approx(2 * STEP_VX)


def test_s_decreases_to_zero_without_reverse():
    vx, wz, _ = tap(STEP_VX, 0.0, "s")
    assert vx == pytest.approx(0.0)
    assert wz == pytest.approx(0.0)
    vx, wz, _ = tap(0.0, 0.0, "S")
    assert vx == pytest.approx(0.0)


def test_a_and_d_accumulate_yaw():
    vx, wz, _ = tap(0.0, 0.0, "a")
    assert vx == pytest.approx(0.0)
    assert wz == pytest.approx(STEP_WZ)
    vx, wz, _ = tap(vx, wz, "d")
    assert wz == pytest.approx(0.0)
    vx, wz, _ = tap(vx, wz, "D")
    assert wz == pytest.approx(-STEP_WZ)


def test_axes_are_independent():
    vx, wz, _ = tap(0.0, 0.0, "w")
    vx, wz, _ = tap(vx, wz, "a")
    assert vx == pytest.approx(STEP_VX)
    assert wz == pytest.approx(STEP_WZ)


def test_space_and_k_zero_both_axes():
    vx, wz, action = tap(0.15, -0.20, " ")
    assert action is None
    assert vx == 0.0
    assert wz == 0.0
    vx, wz, action = tap(0.10, 0.20, "k")
    assert action is None
    assert vx == 0.0
    assert wz == 0.0


def test_q_quits_without_changing_speed():
    vx, wz, action = tap(0.10, 0.20, "q")
    assert action == "quit"
    assert vx == pytest.approx(0.10)
    assert wz == pytest.approx(0.20)


def test_clamps_to_max_vx_and_max_wz():
    vx, wz = 0.0, 0.0
    for _ in range(8):
        vx, wz, _ = tap(vx, wz, "w")
    assert vx == pytest.approx(MAX_VX)
    vx, wz = 0.0, 0.0
    for _ in range(8):
        vx, wz, _ = tap(vx, wz, "a")
    assert wz == pytest.approx(MAX_WZ)
    for _ in range(16):
        vx, wz, _ = tap(vx, wz, "d")
    assert wz == pytest.approx(-MAX_WZ)


def test_parser_defaults_include_wasd_steps():
    parsed = teleop.build_parser().parse_args([])
    assert parsed.vx_step == pytest.approx(0.05)
    assert parsed.wz_step == pytest.approx(0.10)
    assert parsed.max_vx == pytest.approx(0.20)
    assert parsed.max_wz == pytest.approx(0.40)
