"""Scene regression checks with no simulator, flight controller or GPU."""
import json
from pathlib import Path
import socket
import tempfile
import unittest
from xml.etree import ElementTree as ET

import mid360

HERE = Path(__file__).resolve().parent
FIELDS = json.loads((HERE / 'nuedc/fields.json').read_text())


def load(year):
    return ET.parse(HERE / f'worlds/nuedc_{year}.world').find('world')


def vector(node, name):
    return list(map(float, node.findtext(name).split()))


class CompetitionWorlds(unittest.TestCase):
    def test_nets(self):
        for year, field in FIELDS.items():
            with self.subTest(year=year):
                world = load(year)
                cage = world.find("model[@name='guard_frame']/link")
                w, h = field['size']
                expected = {(-.04, h/2, 1.305), (w+.04, h/2, 1.305),
                            (w/2, -.04, 1.305), (w/2, h+.04, 1.305), (w/2, h/2, 2.61)}
                panels = [v for v in cage.findall('visual')
                          if v.findtext('material/script/name', '').startswith('NUEDC/net_')]
                sheets = [c for c in cage.findall('collision') if c.find('geometry/box') is not None]
                for objects in (panels, sheets):
                    self.assertEqual(len(objects), 5)
                    self.assertEqual({tuple(vector(v, 'pose')[:3]) for v in objects}, expected)
                for sheet in sheets:
                    pos = vector(sheet, 'pose')
                    size = vector(sheet, 'geometry/box/size')
                    self.assertEqual(size, [.01 if pos[0]!=w/2 else w+.08,
                                            .01 if pos[1]!=h/2 else h+.08,
                                            .01 if pos[2]==2.61 else 2.61])
                for name in world.findall('.//visual/material/script/name'):
                    path = HERE/'models/nuedc/materials/textures'/(name.text.split('/')[-1]+'.png')
                    self.assertTrue(path.is_file(), path)

    def test_mission_layout(self):
        for year, name in ((2024, 'warehouse'), (2026, 'circuit')):
            field = json.loads((HERE.parents[3]/'tasks/simulation'/(name+'.json')).read_text())
            world = load(year)
            origin = world.find("model[@name='static_quadcopter']")
            self.assertEqual(vector(origin, 'pose')[:2], field['home'])
            if year==2024:
                for pair, (x, lo, hi) in zip(field['faces'], field['racks'], strict=True):
                    rack = world.find(f"model[@name='rack_{pair}']")
                    self.assertEqual(vector(rack, 'pose')[:2], [x, (lo+hi)/2])
                    self.assertEqual({n.text for n in rack.findall('.//script/name')},
                                     {'NUEDC/'+tag+face for face in pair for tag in ('rack_', 'face_')})
            else:
                cart = world.find("model[@name='cart_A']")
                self.assertEqual(vector(cart, 'pose')[1]+field['deck_half'], 2.)
        grid = load(2025).find("model[@name='floor']/link")
        self.assertEqual(sum(v.get('name').startswith('survey_dash_') for v in grid.findall('visual')),630)

    def test_lidar_surfaces(self):
        with tempfile.TemporaryDirectory() as tmp, socket.socket(socket.AF_UNIX) as sock:
            endpoint = str(Path(tmp)/'lidar')
            sock.bind(endpoint)
            for year in FIELDS:
                with self.subTest(year=year):
                    world = load(year)
                    def surfaces():
                        aircraft = ET.Element('model')
                        link = ET.fromstring("""<link><inertial><pose>0 0 0 0 0 0</pose><mass>1.5</mass>
                            <inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz><ixy>0</ixy>
                            <ixz>0</ixz><iyz>0</iyz></inertia></inertial></link>""")
                        mid360.mount(world, aircraft, link, endpoint, plugin=Path(__file__))
                        return aircraft.findtext('plugin/boxes'), aircraft.findtext('plugin/deck_boxes')
                    boxes, deck = surfaces()
                    self.assertEqual(bool(deck),year=='2026')
                    world.remove(world.find("model[@name='guard_frame']"))
                    self.assertEqual(surfaces(), (boxes,deck))
                    if year=='2024':
                        world.remove(world.find("model[@name='rack_AB']"))
                        self.assertNotEqual(surfaces()[0], boxes)


if __name__ == '__main__':
    unittest.main()
