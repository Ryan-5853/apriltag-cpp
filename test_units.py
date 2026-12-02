"""Check millimetre API values against metre-based pose estimation."""
import copy
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from app import app, camera, DEFAULT
from coordinates import CoordinateBus
from units import pose_to_mm
from vision import camera_model, process_frame, draw_overlay


class UnitTests(unittest.TestCase):
    def test_known_distorted_pose_converts_submillimetre_values(self):
        cfg = {**copy.deepcopy(DEFAULT), 'calibrated':True,
               'distortion':[.1,-.03,.001,-.002,.01]}
        matrix, dist = camera_model(cfg, 1280, 720)
        half = cfg['tag_size_m']/2
        obj = np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]], np.float64)
        expected_m = np.array([.040123456,-.020654321,.500987654])
        rvec = np.array([.15,-.25,.1])
        corners, _ = cv2.projectPoints(obj,rvec,expected_m,matrix,dist)
        class Detector:
            def detect(self, _):
                from types import SimpleNamespace
                c = corners.reshape(4,2)
                return [SimpleNamespace(tag_id=7,hamming=0,decision_margin=90.,corners=c,center=c.mean(axis=0))]
        _, tags = process_frame(np.zeros((720,1280,3),np.uint8),Detector(),cfg,draw=False)
        original = copy.deepcopy(tags[0]['pose'])
        converted = pose_to_mm(tags[0]['pose'])
        np.testing.assert_allclose([converted[k] for k in ('x','y','z')],expected_m*1000,atol=1e-5)
        for axis in ('x','y','z'):
            self.assertEqual(converted[axis],converted[axis+'_mm'])
            self.assertEqual(converted[axis+'_m'],original[axis])
        self.assertAlmostEqual(converted['distance_mm'],np.linalg.norm(expected_m)*1000,places=5)
        np.testing.assert_allclose(np.array(converted['T_camera_tag'])[:3,3],expected_m*1000,atol=1e-5)
        np.testing.assert_array_equal(np.array(converted['T_camera_tag'])[:3,:3],original['rotation_matrix'])
        self.assertEqual(converted['T_camera_tag'][3],[0.,0.,0.,1.])
        self.assertEqual(converted['T_camera_tag_m'],original['T_camera_tag'])
        self.assertEqual(tags[0]['pose'],original)
        self.assertEqual(converted['unit'],'mm')
        self.assertEqual(converted['reprojection_error_px'],original['reprojection_error_px'])

    def test_status_api_explicit_mm_schema_and_preserved_config(self):
        pose = dict(x=.01234567,y=-.00012345,z=.50000123,distance_m=.50015362,
                    reprojection_error_px=.25,approximate=False)
        with patch.dict(camera.state,tags=[{'id':7,'pose':pose}]):
            response = app.test_client().get('/api/status').json
            self.assertEqual(response['coordinate_unit'],'mm')
            self.assertEqual(response['coordinate_schema_version'],2)
            self.assertAlmostEqual(response['tags'][0]['pose']['x'],12.34567)
            self.assertAlmostEqual(response['tags'][0]['pose']['y'],-.12345)
            self.assertEqual(camera.state['tags'][0]['pose']['x'],.01234567)
            self.assertEqual(response['config']['tag_size_m'],camera.config['tag_size_m'])
        self.assertIsNone(pose_to_mm(None))

    def test_coordinate_stream_includes_unit_when_running_or_stopped(self):
        bus = CoordinateBus()
        self.assertEqual(bus.snapshot()['coordinate_unit'],'mm')
        bus.publish({'running':True,'tags':[{'id':7,'pose':pose_to_mm(dict(x=.01,y=-.02,z=.3,distance_m=.31))}]})
        event = next(bus.events())
        self.assertIn(b'"coordinate_unit":"mm"',event)
        self.assertIn(b'"x":10.0',event)
        bus.publish({'running':False,'tags':[]})
        self.assertEqual(bus.snapshot()['coordinate_schema_version'],2)

    def test_preview_converts_text_but_preserves_axes_metre_scale(self):
        pose = dict(x=.01234567,y=-.00012345,z=.50000123,rvec=[0.,0.,0.])
        with patch('vision.cv2.putText',wraps=cv2.putText) as text, patch('vision.cv2.drawFrameAxes') as axes:
            draw_overlay(np.zeros((240,640,3),np.uint8),[{'id':7,'center_px':[320,120],
                         'corners_px':[[300,100],[340,100],[340,140],[300,140]],'pose':pose}],DEFAULT)
        self.assertEqual(text.call_args_list[-1].args[1],'+12.346 -0.123 500.001 mm')
        np.testing.assert_array_equal(axes.call_args.args[4],[pose['x'],pose['y'],pose['z']])


if __name__ == '__main__':
    unittest.main()
