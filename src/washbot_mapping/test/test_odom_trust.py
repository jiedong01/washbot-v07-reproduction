# Copyright 2026 WashBot Project Contributors

from washbot_mapping.odom_trust import (
    OdomTrustScheduler,
    TrustRegime,
    run_self_test,
    scale_diag,
)


def test_odom_trust_self_test_passes():
    run_self_test()


def test_scale_diag_preserves_unavailable_and_scales_gyro_z():
    unavailable = scale_diag([-1.0] + [0.0] * 8, (8,), 10.0)
    assert unavailable[0] == -1.0
    scaled = scale_diag(
        [1e-6, 0.0, 0.0, 0.0, 1e-6, 0.0, 0.0, 0.0, 1e-4],
        (8,),
        15.0,
    )
    assert scaled[8] == 1.5e-3


def test_maneuver_then_steady_and_bump_priority():
    sched = OdomTrustScheduler()
    steady = sched.update(0.0, vx=0.05, wz=0.0, cmd_vx=0.05, cmd_wz=0.0)
    assert steady.regime == TrustRegime.STEADY
    turn = sched.update(0.1, vx=0.05, wz=0.12, cmd_vx=0.05, cmd_wz=0.12)
    assert turn.regime == TrustRegime.MANEUVER
    assert turn.scales.imu_gyro == 1.0
    # Past hold with constant turn: STEADY (inflate IMU again).
    later = sched.update(2.0, vx=0.05, wz=0.12, cmd_vx=0.05, cmd_wz=0.12)
    assert later.regime == TrustRegime.STEADY
    bump = sched.update(
        2.05, vx=0.05, wz=0.12, ax=0.0, ay=0.0, az=13.0
    )
    assert bump.regime == TrustRegime.BUMP
