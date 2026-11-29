"""Regression evidence for unchanged local geometry, with no ROS or hardware."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest
import numpy as np


def load(name, path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec); sys.modules[name]=module
    spec.loader.exec_module(module)
    return module


HERE=Path(__file__).resolve().parents[1]
core=load('mode48_pure_test',HERE/'washbot_decision/mode48_1_perception_core.py')


def scan(d=.200,theta=0.,endpoint=None,gap=None,missing=False):
    angles=np.linspace(-math.pi/2,math.pi/2,721)
    rays=np.column_stack((-np.sin(angles),np.cos(angles)))
    normal=np.array([-math.sin(theta),math.cos(theta)])
    tangent=np.array([math.cos(theta),math.sin(theta)])
    denominator=rays@normal
    distances=np.divide(d,denominator,out=np.full(721,20.),where=denominator>.001)
    u=(rays*distances[:,None])@tangent
    body=(distances>0)&(distances<10.)
    if endpoint is not None: body &= u<=endpoint
    if gap is not None: body &= (u<gap[0])|(u>gap[1])
    ranges=np.where(body,distances,np.inf if missing else 4.)
    return core.Scan(1,angles[0],angles[1]-angles[0],ranges,.02,12.)


class PerceptionExtractionTests(unittest.TestCase):
    def test_lateral_heading(self):
        for d in (.15,.20,.25,.304):
            for theta in (-.15,0.,.12):
                with self.subTest(d=d,theta=theta):
                    fit=core.fit_local(scan(d,theta),core.GeometryConfig())
                    self.assertIsNotNone(fit)
                    self.assertAlmostEqual(fit.distance,d,delta=.003)
                    self.assertAlmostEqual(fit.tangent,theta,delta=.015)

    def test_finite_empty_continuation_endpoint(self):
        fit=core.fit_local(scan(endpoint=.25),core.GeometryConfig())
        self.assertIsNotNone(fit.endpoint)
        self.assertAlmostEqual(fit.endpoint[0],.25,delta=.01)

    def test_missing_returns_not_edge(self):
        self.assertIsNone(core.fit_local(scan(endpoint=.25,missing=True),core.GeometryConfig()).endpoint)

    def test_wheel_arch_not_edge(self):
        self.assertIsNone(core.fit_local(scan(gap=(.20,.34)),core.GeometryConfig()).endpoint)

    def test_continuing_wall_not_edge(self):
        self.assertIsNone(core.fit_local(scan(),core.GeometryConfig()).endpoint)

    def test_raw_edge_matches_fit_endpoint(self):
        s=scan(endpoint=.25); cfg=core.GeometryConfig()
        fit=core.fit_local(s,cfg)
        raw=core.edge_from_raw_scan(s,cfg,fit.tangent,fit.distance)
        np.testing.assert_allclose(raw.endpoint,fit.endpoint,atol=.01)

    def test_sensor_leases_reject_duplicate_and_backwards(self):
        freshness=core.Freshness()
        self.assertTrue(freshness.touch('scan',1.,100))
        self.assertFalse(freshness.touch('scan',2.,100))
        self.assertFalse(freshness.touch('scan',3.,99))
        self.assertEqual(freshness.received['scan'],1.)

    def test_no_executor_in_extracted_module(self):
        self.assertFalse(hasattr(core,'GeometryController'))
        self.assertFalse(hasattr(core,'LocalScanGeometry'))


if __name__=='__main__': unittest.main(verbosity=2)
