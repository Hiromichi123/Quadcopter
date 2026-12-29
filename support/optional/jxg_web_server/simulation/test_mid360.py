"""Offline regression checks. Run with python3 -m unittest discover -s simulation."""

import math
from pathlib import Path
import socket
import tempfile
import time
import unittest
from xml.etree import ElementTree as ET

import mid360
from mid360_stream import HEADER, POINTS, SIGNATURE, LocalStream


class Installation(unittest.TestCase):
    def setUp(self):
        self.world = ET.Element("world")
        self.aircraft = ET.Element("model")
        self.link = ET.SubElement(self.aircraft, "link")
        mass = ET.SubElement(self.link, "inertial")
        ET.SubElement(mass, "mass").text = "1.5"
        ET.SubElement(mass, "pose").text = "0 0 0 0 0 0"
        tensor = ET.SubElement(mass, "inertia")
        for axis in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
            ET.SubElement(tensor, axis).text = "0"

    def test_removal(self):
        before = ET.tostring(self.aircraft)
        mid360.mount(self.world, self.aircraft, self.link, None, dict(mid360.DEFAULT, enabled=False))
        self.assertEqual(before, ET.tostring(self.aircraft))

    def test_default_keeps_original_mass_and_pose(self):
        mid360.mount(self.world, self.aircraft, self.link, None)
        self.assertAlmostEqual(float(self.link.findtext("inertial/mass")), 1.765)
        self.assertAlmostEqual(float(self.link.findtext("inertial/pose").split()[2]), .093*.265/1.765)
        self.assertAlmostEqual(float(self.link.findtext("collision/pose").split()[2]), .093)
        self.assertEqual(len(self.link.findall("visual")), 6)

    def test_rotated_lever_arms(self):
        for i in range(6):
            model = ET.SubElement(self.world, "model", name=f"hall_{i}")
            ET.SubElement(model, "pose").text = f"{i} 0 0 0 0 0"
            model.append(ET.fromstring("""<link><collision><pose>0 0 0 0 0 0</pose>
                <geometry><box><size>1 1 1</size></box></geometry></collision></link>"""))
        with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_UNIX) as sock:
            endpoint = str(Path(folder)/"lidar")
            sock.bind(endpoint)
            config = dict(enabled=True, xyz_mm=[100, 20, 80], rpy_deg=[0, 90, 0])
            mid360.mount(self.world, self.aircraft, self.link, endpoint, config, Path(__file__))
        for path, expected in (
            ("plugin/imu_offset", [.100, .04329, .069]),
            ("plugin/lidar_offset", [.14412, .020, .080]),
            ("link/collision/pose", [.130, .020, .080, 0, math.pi/2, 0]),
        ):
            actual = list(map(float, self.aircraft.findtext(path).split()))
            for a, b in zip(actual, expected, strict=True):
                self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(float(self.link.findtext("inertial/inertia/ixz")),
                               -1.5*.265/1.765*.130*.080)

    def test_reject_invalid(self):
        for change in (dict(enabled=1), dict(xyz_mm=[0,0]), dict(xyz_mm=[True,0,1]),
                       dict(xyz_mm=[301,0,0]), dict(rpy_deg=[0,181,0]),
                       dict(rpy_deg=[0, math.nan, 0]), dict(plugin="/tmp/plugin")):
            with self.assertRaises(ValueError):
                mid360.validate(dict(mid360.DEFAULT, **change))

    def test_receiver(self):
        with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_UNIX) as client:
            stream = LocalStream(Path(folder))
            try:
                client.connect(stream.path)
                packet = HEADER.pack(100, 0, 0, 1, 0, 0, 0, POINTS, SIGNATURE)
                cloud = bytes(POINTS * 12)
                client.sendall(packet[:7])
                client.sendall(packet[7:] + cloud)
                for _ in range(100):
                    if stream.scan:
                        break
                    time.sleep(.005)
                self.assertTrue(stream.status()["fresh"])
                self.assertEqual(stream.status()["acc_g"], [0, 0, 1])
                self.assertTrue(stream.pcd().endswith(b"DATA binary\n" + cloud))
            finally:
                stream.close()
            self.assertFalse(stream.thread.is_alive())


if __name__ == "__main__":
    unittest.main()
