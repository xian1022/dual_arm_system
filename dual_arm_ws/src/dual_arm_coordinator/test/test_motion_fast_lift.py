"""Prototype fast lift and B pick correction in the motion gateway (user decision 2026-12-03).

Fast lift: a contact move that goes up runs its first lift_slow_m at contact speed, so the cup
leaves the object slowly, and the rest at transport speed (11-26: a 36 mm lift took 3-4 s).
B pick correction: arm 2's taught B poses are moved sideways to where the camera saw the object,
keeping each pose's height and tool axis.
"""
import math
from pathlib import Path
import unittest

import numpy as np

from dual_arm_coordinator.gateways.motion import MotionGateway
from dual_arm_coordinator.kinematics import CadKinematics
from dual_arm_coordinator.motion_math import (joint_line, line_drift, line_points, prepare_b_poses, solve_line,
                                              solve_line_holding_tool,
                                              tcp_position, tool_tilt_deg, trapezoid_times)
from dual_arm_coordinator.workflow.ports import TaskFault

PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE.parent / 'dual_arm_description' / 'urdf' / 'dual_arm_cad.urdf.xacro'
COUNT = math.radians(300.0) / 1023.0
# arm1's taught B release (350, 731, 702, 697) through calibration_prototype.yaml, in radians.
RELEASE = [(350 - 192.3) * COUNT, (731 - 631.35) * COUNT, (702 - 699.55) * COUNT, (697 - 512) * COUNT]
CONTACT, TRANSPORT, ACCELERATION = 0.5 * 0.2, 0.5 * 1.0, 1.0 * 0.3
MODEL = CadKinematics(URDF.read_text(encoding='utf-8'), 'arm1', 12.0)


class Node:
    def get_logger(self):
        return self

    def info(self, message):
        pass


def seconds(point):
    return point.time_from_start.sec + point.time_from_start.nanosec * 1e-9


def gateway(lift_slow=0.008):
    g = MotionGateway.__new__(MotionGateway)
    g._models = {'arm1': MODEL}
    g._cfg = {'max_velocity_rad_s': 0.5, 'max_acceleration_rad_s2': 1.0, 'waypoint_step_m': 0.002,
              'waypoint_joint_jump_rad': 0.15}
    g._speeds = {'transport_scale': 1.0, 'contact_scale': 0.2, 'acceleration_scale': 0.3}
    g._lift_slow = lift_slow
    g._fresh_start = lambda arm, path, label: [list(q) for q in path]
    g._require_valid_all = lambda arm, path, label: None
    g._wait_still = lambda arm, label: None
    g.sent = []
    g._send = lambda arm, trajectory, path, label: g.sent.append(trajectory)
    return g


def lift_path(z=0.057):
    p = tcp_position(MODEL, RELEASE)
    return solve_line_holding_tool(MODEL, RELEASE, line_points(p, (p[0], p[1], z), 0.002), 0.15)


class FastLift(unittest.TestCase):
    def run_path(self, g, path):
        g._execute_path('arm1', path, 'test')
        points = g.sent[-1].points
        return [list(point.positions) for point in points], [seconds(point) for point in points]

    def test_the_first_part_is_slow_and_the_lift_is_shorter(self):
        path, times = self.run_path(gateway(), lift_path())
        start_z = float(tcp_position(MODEL, path[0])[2])
        slow = 0
        for p, q, t1, t2 in zip(path, path[1:], times, times[1:]):
            if float(tcp_position(MODEL, p)[2]) - start_z < 0.008:
                slow += 1
                self.assertLessEqual(max(abs(a - b) for a, b in zip(p, q)) / (t2 - t1), CONTACT * 1.01)
        self.assertGreater(slow, 2)
        before = trapezoid_times(path, CONTACT, ACCELERATION)[-1]
        self.assertLess(times[-1], before - 0.3)

    def test_a_descent_keeps_contact_speed(self):
        path = list(reversed(lift_path()))
        _path, times = self.run_path(gateway(), path)
        np.testing.assert_allclose(times, trapezoid_times(path, CONTACT, ACCELERATION), atol=1e-6)

    def test_without_the_setting_a_lift_keeps_contact_speed(self):
        path = lift_path()
        _path, times = self.run_path(gateway(None), path)
        np.testing.assert_allclose(times, trapezoid_times(path, CONTACT, ACCELERATION), atol=1e-6)

    def test_a_taught_joint_line_lift_is_fast_too(self):
        g = gateway()
        g.current = lambda arm: list(RELEASE)
        target = lift_path()[-1]
        g._move_joint_line('arm1', target, 'test', 0.01)
        times = [seconds(point) for point in g.sent[-1].points]
        path = joint_line(RELEASE, target, 0.01)
        self.assertLess(times[-1], trapezoid_times(path, CONTACT, ACCELERATION)[-1] - 0.2)


class WaypointStep(unittest.TestCase):
    """Prototype waypoint_step_m 0.004 (2026-12-03): the joint path between points stays on the line."""

    @staticmethod
    def drift(path):
        dense = [path[0]]
        for a, b in zip(path, path[1:]):
            dense += joint_line(a, b, 0.001)[1:]
        return line_drift(MODEL, dense)

    def test_zone_a_descents_stay_within_a_tenth_of_a_millimetre(self):
        checked = 0
        for x in (-0.28, -0.22, -0.17, -0.12):
            for y in (-0.10, -0.04, 0.02, 0.08):
                try:
                    above = MODEL.solve((x, y, 0.052), RELEASE)
                    path = solve_line(MODEL, above, line_points((x, y, 0.052), (x, y, 0.0163), 0.004), 0.15)
                except ValueError:
                    continue  # outside arm 1's reach in the model
                with self.subTest(x=x, y=y):
                    self.assertLess(self.drift(path), 1e-4)
                checked += 1
        self.assertGreaterEqual(checked, 8)

    def test_the_tilted_b_lift_stays_within_a_tenth_of_a_millimetre(self):
        p = tcp_position(MODEL, RELEASE)
        path = solve_line_holding_tool(MODEL, RELEASE, line_points(p, (p[0], p[1], 0.057), 0.004), 0.15)
        self.assertLess(self.drift(path), 1e-4)


class BPickCorrection(unittest.TestCase):
    def setUp(self):
        self.g = gateway()
        self.g._b_poses = prepare_b_poses({'arm1': MODEL}, {'arm1': RELEASE}, 0.0, 0.052)
        self.g._b_teach = {'arrival_tolerance_raw': 4, 'above_arrival_tolerance_raw': 6}
        self.g._contact_lift = {}
        self.g._node = Node()
        self.moved = []
        self.g._move_taught = lambda arm, target, label, contact, teach, tolerance=None: self.moved.append(target)

    def test_without_xy_the_taught_pose_is_used(self):
        for name, key in (('contact', 'release'), ('above', 'above')):
            self.assertEqual(self.g.b_pose('arm1', name), self.g._b_poses['arm1'][key])

    def test_each_pose_moves_sideways_to_the_observed_object(self):
        taught = self.g._b_poses['arm1']
        xy = (taught['xy'][0] + 0.011, taught['xy'][1] - 0.004)
        for name, key in (('contact', 'release'), ('above', 'above')):
            with self.subTest(name):
                q = self.g.b_pose('arm1', name, xy)
                before, after = tcp_position(MODEL, taught[key]), tcp_position(MODEL, q)
                np.testing.assert_allclose(after, (xy[0], xy[1], before[2]), atol=2e-4)
                self.assertAlmostEqual(tool_tilt_deg(MODEL, q), tool_tilt_deg(MODEL, taught[key]), delta=0.2)

    def test_move_b_goes_to_the_shifted_pose(self):
        taught = self.g._b_poses['arm1']
        xy = (taught['xy'][0] + 0.005, taught['xy'][1])
        self.g.move_b('arm1', 'above', xy=xy)
        self.g.move_b('arm1', 'contact', contact=True, xy=xy)
        self.assertEqual(self.moved, [self.g.b_pose('arm1', 'above', xy), self.g.b_pose('arm1', 'contact', xy)])

    def test_an_unreachable_shift_faults(self):
        with self.assertRaises(TaskFault):
            self.g.b_pose('arm1', 'contact', (5.0, 5.0))


if __name__ == '__main__':
    unittest.main()
