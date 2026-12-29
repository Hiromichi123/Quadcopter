"""No Gazebo, display, GPU or autopilot required."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from flight import Flight
from optics import HEADER, LIMITS, RGB_BYTES, OnboardCamera
from server import Service

LIGHT = {key: low for key, (low, _) in LIMITS.items()} | {'resolution': 512}
RGB = bytes((41, 110, 167)) * (RGB_BYTES // 3)


class CameraFrames(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.directory = Path(folder.name)
        self.native = self.directory / 'down.ppm'
        self.native.write_bytes(b'original')
        self.camera = OnboardCamera(self.directory)
        self.camera.configure('enhanced', LIGHT)
        self.token = self.camera.ticket()

    def request(self, sim=1, age=0):
        pose = dict(sim=sim, stamp=time.monotonic()-age)
        return self.camera.request(self.token, 1, pose, [])

    def test_exposure_stamp_and_no_replay(self):
        frame = self.request(age=.14)['frame']
        self.assertTrue(self.camera.submit(self.token, frame, 1, RGB))
        self.assertGreater(time.time()-self.camera.path.stat().st_mtime, .13)
        self.assertEqual(self.camera.path.read_bytes(), HEADER + RGB)
        self.assertTrue(self.camera.status()['ready'])
        self.assertFalse(self.camera.submit(self.token, frame, 1, RGB))
        self.assertNotIn('frame', self.request())
        self.assertEqual(self.native.read_bytes(), b'original')

    def test_paused_expired_and_late(self):
        self.assertNotIn('frame', self.camera.request(self.token, 1, None, []))
        self.assertNotIn('frame', self.request(age=.51))
        frame = self.request()['frame']
        with patch('optics.time.monotonic', return_value=time.monotonic()+.6):
            self.assertFalse(self.camera.submit(self.token, frame, 1, RGB))
        self.assertFalse(self.camera.path.exists())
        self.assertFalse(self.camera.status()['ready'])

    def test_reconfigure_drops_work_and_clears_pixels(self):
        self.assertTrue(self.camera.submit(self.token, self.request()['frame'], 1, RGB))
        in_flight = self.request(2)['frame']
        self.camera.configure('enhanced', LIGHT | {'ev': 1})
        self.assertEqual(self.camera.ticket(), self.token)
        self.assertFalse(self.camera.submit(self.token, in_flight, 1, RGB))
        self.assertFalse(self.camera.path.exists())
        self.assertFalse(self.camera.status()['ready'])
        self.camera.configure('native')
        self.assertFalse(self.camera.ticket())
        with self.assertRaises(ValueError):
            self.request()
        self.assertEqual(self.native.read_bytes(), b'original')

    def test_only_matching_frame_and_revision(self):
        frame = self.request()['frame']
        with self.assertRaises(ValueError):
            self.camera.submit('other', frame, 1, RGB)
        with self.assertRaises(ValueError):
            self.camera.submit(self.token, frame, 1, b'short')
        next_frame = self.request(2)['frame']
        self.assertFalse(self.camera.submit(self.token, frame, 1, RGB))
        self.assertFalse(self.camera.submit(self.token, next_frame, 2, RGB))

    def test_invalid_light_does_not_change_active_configuration(self):
        for fields in ({'ev': True}, {'glare': float('nan')}, {'sun': -1},
                       {'resolution': 4000}, {'script': 'unknown'}):
            with self.assertRaises(ValueError):
                self.camera.configure('enhanced', LIGHT | fields)
        self.assertEqual(self.camera.status()['light'], LIGHT)
        self.assertEqual(self.camera.ticket(), self.token)

    def test_new_controls_are_optional_and_bounded(self):
        self.assertEqual(self.camera.status()['light'], LIGHT)
        controls = dict(weather=93, period=15, seed=42, ledTemp=3200, uneven=73,
                        gloss=17, autoEV=1.5, shutterMs=6, readoutMs=9, noise=22)
        self.camera.configure('enhanced', LIGHT | controls)
        self.assertEqual(self.camera.status()['light'], LIGHT | controls)
        for key, value in [('seed', 3.5), ('seed', True), ('period', 0), ('noise', 101),
                           ('shutterMs', 41), ('autoEV', -1), ('weather', float('nan'))]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.camera.configure('enhanced', LIGHT | controls | {key: value})

    def test_exposure_matches_accepted_image_only(self):
        meter = dict(sim=2.5, autoEV=-.7, shutterMs=7.3, cloudPct=38)
        for fields in ({'sim': 2}, {'autoEV': float('nan')}, {'cloudPct': True}, {'shutterMs': 54}):
            with self.assertRaises(ValueError):
                self.camera.submit(self.token, self.request(2.5)['frame'], 1, RGB,
                                   exposure=json.dumps(meter | fields))
        self.assertIsNone(self.camera.status()['exposure'])
        self.assertFalse(self.camera.path.exists())
        frame = self.request(2.5)['frame']
        self.assertTrue(self.camera.submit(self.token, frame, 1, RGB, exposure=json.dumps(meter)))
        self.assertEqual(self.camera.status()['exposure'], meter)
        self.camera.configure('enhanced', LIGHT | {'weather': 10})
        self.assertIsNone(self.camera.status()['exposure'])

    def test_readiness_and_running_lock(self):
        flight = Flight(self.directory)
        flight.px4 = SimpleNamespace(poll=lambda: None)
        (self.directory/'px4-ready').touch()
        (self.directory/'pose').write_text(f'{time.monotonic()} 1 0 0 1 0 0 0 0 0 0')
        self.assertTrue(flight.status()['ready'])
        self.native.unlink()
        self.assertFalse(flight.status()["ready"])
        flight.optics = self.camera
        self.assertFalse(flight.status()['ready'])
        self.assertTrue(self.camera.submit(self.token, self.request()['frame'], 1, RGB))
        self.assertTrue(flight.status()['ready'])
        with patch('optics.time.monotonic', return_value=time.monotonic()+.6):
            self.assertFalse(flight.status()['ready'])
        flight.proc = flight.px4
        service = SimpleNamespace(lock=threading.Lock(), session=SimpleNamespace(id='a', flight=flight))
        for action in ('optics', 'reset', 'refresh'):
            with self.assertRaises(ValueError):
                Service.command(service, dict(id='a', action=action, source='native'))
        self.assertEqual(self.camera.ticket(), self.token)


if __name__ == '__main__':
    unittest.main()
