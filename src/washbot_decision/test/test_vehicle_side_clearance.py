"""Analytic configured footprint sweep against a convex rectangular car corner.

This verifies the configured body model, not a new measurement of the real shell.
The live costmap collision checker remains mandatory for other obstacles.
"""
import math
import pytest
from washbot_decision.vehicle_side_config import CONFIG as C

@pytest.mark.parametrize('lateral',[.15,.17,.20,.23,.25])
def test_corner_swept_disc_clearance(lateral):
    radius=lateral+C['lidar_y']
    # Production nav2_mode48_1.yaml: 0.20m disc + 0.01m padding, unchanged.
    body=.20+.01
    points=[(radius*math.sin(i*math.pi/400),-radius*math.cos(i*math.pi/400)) for i in range(201)]
    # Solid vehicle quadrant x<=0,y>=0; nearest point on it is the endpoint.
    assert min(math.hypot(x,y)-body for x,y in points)>=lateral+C['lidar_y']-body-1e-12
    count=max(2,math.ceil(math.pi*radius/2/.025))
    # Conservative chord discretization error of the existing path sampler.
    chord_clearance=radius*math.cos(math.pi/(4*count))-body
    assert chord_clearance>.09
