import json
import math
from xml.etree import ElementTree as ET


BASE = '$(find ego_planner)/launch/'
ODOM = 'visual_slam/odom'


def load_scene(path):
    return json.loads(path.read_text())


def launch_xml(scene, routes, rviz=None):
    root = ET.Element('launch')

    def include(filename, args):
        node = ET.SubElement(root, 'include', file=BASE + filename)
        for name, value in args.items():
            ET.SubElement(node, 'arg', name=name, value=str(value))

    for i, route in enumerate(routes):
        common = {'drone_id': i, 'odometry_topic': ODOM}
        common.update({f'map_size_{axis}_': v for axis, v in zip('xyz', scene['map_size_m'])})
        args = dict(common, obj_num_set=0, cx=321.04638671875, cy=243.44969177246094,
                    fx=387.229248046875, fy=387.229248046875,
                    camera_pose_topic='pcl_render_node/camera_pose', depth_topic='pcl_render_node/depth',
                    cloud_topic='pcl_render_node/cloud', flight_type=2, point_num=len(route),
                    max_vel=scene['max_velocity_m_s'], max_acc=scene['max_acceleration_m_s2'],
                    planning_horizon=7.5, use_distinctive_trajs='true')
        padded = route + [route[-1]] * (5 - len(route))
        for j, point in enumerate(padded):
            args.update({f'point{j}_{a}': v for a, v in zip('xyz', scene['points'][point])})
        include('advanced_param.xml', args)
        # Here this upstream flag only disables auto-trigger; all nodes are still simulated.
        ET.SubElement(root, 'param', name=f'/drone_{i}_ego_planner_node/fsm/realworld_experiment',
                      value='true', type='bool')
        server = ET.SubElement(root, 'node', pkg='ego_planner', type='traj_server',
                               name=f'drone_{i}_traj_server', required='true')
        for name, target in [('position_cmd', 'pos_cmd'), ('~planning/bspline', 'bspline')]:
            ET.SubElement(server, 'remap', {'from': name, 'to': f'/drone_{i}_planning/{target}'})
        ET.SubElement(server, 'param', name='traj_server/time_forward', value='1.0', type='double')
        include('simulator.xml', dict(common, **{f'init_{a}_': v for a, v in zip('xyz', scene['start_m'][i])}))
    if rviz:
        ET.SubElement(root, 'node', pkg='rviz', type='rviz', name='course_rviz', args=f'-d "{rviz}"')
    return ET.tostring(root, encoding='unicode') + '\n'


class Tracker:
    def __init__(self, points, route, radius, start, start_ns):
        self.points = points
        self.route = route
        self.radius = radius
        self.start_ns = self.last_ns = start_ns
        self.last = start
        self.distance = 0.0
        self.events = []

    @property
    def complete(self):
        return len(self.events) == len(self.route)

    def sample(self, stamp, position):
        if self.complete or stamp <= self.last_ns:
            return
        self.distance += math.dist(self.last, position)
        self.last, self.last_ns = position, stamp
        expected = self.route[len(self.events)]
        offset = math.dist(position, self.points[expected])
        if offset <= self.radius:
            self.events.append({'point': expected, 'stamp_ns': stamp,
                                'elapsed_s': (stamp - self.start_ns) / 1e9,
                                'distance_to_point_m': offset, 'odometry_m': position})
