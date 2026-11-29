"""Run with ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1; no hardware opened."""
import dataclasses
import os
from pathlib import Path
import struct
import tempfile
import time
import unittest
from unittest.mock import Mock

import cv2
import numpy as np
from sensor_msgs.msg import Image,PointCloud2,PointField
from photo_capture.storage import fresh_frames,select_pair,cloud_arrays,save_capture


def cloud(big=False):
    m=PointCloud2();m.header.frame_id='optical';m.header.stamp.sec=10
    m.width=2;m.height=2;m.point_step=16;m.row_step=36;m.is_bigendian=big
    m.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z','rgb'))]
    buf=bytearray(72);endian='>' if big else '<'
    for i in range(4):
        struct.pack_into(endian+'fffI',buf,(i//2)*36+(i%2)*16,
                         float('nan') if i==3 else float(i),0.5,2.0,0x123456)
    m.data=bytes(buf)
    return m


class CaptureTests(unittest.TestCase):
    def test_cloud_padding_endian_color_nan(self):
        for big in (False,True):
            xyz,colors,colored=cloud_arrays(cloud(big))
            self.assertEqual(len(xyz),3)
            np.testing.assert_equal(colors,[[18,52,86]]*3)
            np.testing.assert_allclose(xyz[:,0],[0,1,2])
            self.assertTrue(colored)

    def test_post_key_freshness_and_unsync(self):
        a=cloud();b=cloud();b.header.stamp.nanosec=100000000
        self.assertFalse(fresh_frames([(5,a)],10000000000,4,10100000000))
        self.assertFalse(fresh_frames([(3,a)],9000000000,4,10100000000))
        self.assertFalse(fresh_frames([(5,a)],9000000000,4,12000000000))
        self.assertEqual(len(fresh_frames([(5,a)],9000000000,4,10100000000)),1)
        self.assertIsNone(select_pair([a],[b],50))
        self.assertIsNotNone(select_pair([a],[a],50))

    def test_png_ply_preview_metadata_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            for p in ('rgb','depth','pointcloud','metadata'): (root/p).mkdir()
            image=Image();image.header.frame_id='optical';image.header.stamp.sec=10
            image.width=2;image.height=2;image.encoding='bgr8';image.step=6
            image.data=bytes(range(12))
            record=save_capture(root,1,{'rgb':image,'pointcloud':cloud()}, {'intrinsics':[np.float64(60.)]})
            self.assertTrue(record['success']);self.assertEqual(record['point_count'],3)
            self.assertEqual(cv2.imread(str(next((root/'rgb').glob('*.png')))).shape,(2,2,3))
            self.assertIn('element vertex 3',next((root/'pointcloud').glob('*.ply')).read_text())
            self.assertTrue(next((root/'pointcloud').glob('*preview.png')).is_file())
            self.assertTrue((root/'metadata/capture_0001.yaml').is_file())

    def test_preview_failure_preserves_cloud(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            for p in ('pointcloud','metadata'): (root/p).mkdir()
            with patch('photo_capture.storage.preview',side_effect=RuntimeError('preview unavailable')):
                record=save_capture(root,1,{'pointcloud':cloud()}, {})
            self.assertTrue(record['success']); self.assertEqual(len(list((root/'pointcloud').glob('*.ply'))),1)
            self.assertIn('preview only',record['errors'][0])


class MotionTests(unittest.TestCase):
    def test_existing_gate_zero_and_reverse_block(self):
        import rclpy
        from photo_capture.motion import PhotoMotion,legacy
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'),'219')
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'),'1')
        rclpy.init(args=[]);node=PhotoMotion()
        real=node._publisher;node._publisher=Mock()
        try:
            node.key('w');node._publish_current()
            self.assertEqual(node.control.command(),(0.0,0.0))
            node._control=dataclasses.replace(node.control,motion='forward')
            node._publish_current()
            self.assertEqual(node.control.command(),(0.0,0.0))
            node._control=dataclasses.replace(node.control,motion='forward')
            node.key('x')
            self.assertEqual(node._publisher.publish.call_args[0][0].linear.x,0.0)
            node._control=dataclasses.replace(node.control,motion='left')
            node.key('q')
            self.assertEqual(node.control.command(),(0.0,0.0))
            for _ in range(20):node.key('+')
            self.assertLessEqual(node.control.linear_speed,.03)
            self.assertLessEqual(node.control.angular_speed,.15)
            self.assertTrue(legacy.protocol5_direction_reasons(Mock(),'reverse'))
            node.zero_burst()
            self.assertGreaterEqual(node.published_zero_frames,legacy.ZERO_BURST_FRAMES)
        finally:
            node._publisher=real;node.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
