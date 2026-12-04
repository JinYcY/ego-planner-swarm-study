import pathlib
import unittest
from xml.etree import ElementTree as ET

from mission import Tracker, launch_xml, load_scene

SCENE = load_scene(pathlib.Path(__file__).with_name('facility.json'))


class MissionTests(unittest.TestCase):
    def test_arrivals_only_in_order_and_distance_stops_at_last(self):
        tracker = Tracker({'A': (2, 0, 0), 'B': (4, 0, 0)}, ['A', 'B'], 0.5,
                          (0, 0, 0), 1_000_000_000)
        for n, x in [(2, 4), (3, 2), (4, 2.5), (5, 4), (6, 9)]:
            tracker.sample(n * 1_000_000_000, (x, 0, 0))
        self.assertEqual([e['point'] for e in tracker.events], ['A', 'B'])
        self.assertEqual([e['elapsed_s'] for e in tracker.events], [2, 4])
        self.assertEqual(tracker.distance, 8.0)

    def test_launch_fills_all_five_slots_and_only_two_simulators(self):
        routes = [['P1'], ['P6', 'P5', 'P4', 'P3', 'P2']]
        root = ET.fromstring(launch_xml(SCENE, routes))
        self.assertEqual(len(root.findall("include[@file='$(find ego_planner)/launch/simulator.xml']")), 2)
        params = {p.get('name'): p.get('value') for p in root.findall('param')}
        self.assertEqual(params['/drone_1_ego_planner_node/fsm/realworld_experiment'], 'true')
        for i, route in enumerate(routes):
            self.assertEqual(len(route), int(root.findall('include')[i * 2].find("arg[@name='point_num']").get('value')))
        self.assertEqual(root.findall('include')[2].find("arg[@name='point4_x']").get('value'),
                         str(SCENE['points']['P2'][0]))
