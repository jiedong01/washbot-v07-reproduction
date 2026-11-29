"""Optical registration and business contract checks with declared synthetic depth."""

import numpy as np
import pytest

from maps.site_vehicle.vision import associate_bays, make_confirmation


def observations(depth, *, world=None, bays=None):
    boxes = [{"bbox": [0, 0, 30, 30], "score": 0.96}]
    return associate_bays(
        boxes,
        image_shape=(30, 30, 3),
        depth=depth,
        intrinsics=[[10.0, 0.0, 15.0], [0.0, 10.0, 15.0], [0.0, 0.0, 1.0]],
        base_from_optical=np.eye(4),
        map_from_optical=world,
        bays={} if bays is None else bays,
        stamp_ns=1234,
    )[0]


def test_registered_depth_association_and_units():
    depth = np.full((30, 30), 1000, np.uint16)
    # Optical depth is 1 m in this deliberately simple synthetic frame pair.
    world = np.eye(4)
    world[:2, 3] = [4.0, 6.0]
    polygon = [[3.0, 5.0], [5.0, 5.0], [5.0, 7.0], [3.0, 7.0]]
    for sample in (depth, depth.astype(np.float32) / 1000):
        result = observations(sample, world=world, bays={"A": {"polygon": polygon}})
        assert result["bay_id"] == "A" and result["association"] == "unique_bay"
        assert result["support_median_map_m"] == pytest.approx([3.85, 5.85])
        assert result["stamp_ns"] == 1234 and result["support_point_count"] == 100
    assert observations(depth)["association"] == "missing_map_pose"
    assert observations(depth, world=world)["association"] == "outside_bays"
    assert (
        observations(depth, world=world, bays={key: {"polygon": polygon} for key in "AB"})[
            "association"
        ]
        == "overlapping_bays"
    )


def test_insufficient_or_invalid_depth_never_assigns_bay():
    depth = np.full((30, 30), 9000, np.uint16)
    assert observations(depth, world=np.eye(4))["association"] == "insufficient_depth"
    with pytest.raises(ValueError, match="dimensions"):
        observations(depth[:10], world=np.eye(4))
    with pytest.raises(ValueError, match="dtype|uint16"):
        observations(depth.astype(np.uint8), world=np.eye(4))
    invalid = np.eye(4)
    invalid[0, 0] = 2
    with pytest.raises(ValueError, match="rigid"):
        observations(depth, world=invalid)


def test_confirmation_uses_deployed_contract():
    policy = make_confirmation()
    assert (policy.confidence, policy.duration, policy.max_gap) == (0.90, 30.0, 0.8)
