"""Uji perilaku eksperimen (Tabel 4.8 naskah) memakai shim ROS (sim/fake_ros):

* agent: DUP_IGNORED untuk m_id sama (ts sama atau beda), REJECT_BUSY untuk m_id lain;
* adapter myAGV: pola lorong lurus titik awal -> S12 (kanan=area 1, kiri=area 2) -> S34
  (kanan=area 3, kiri=area 4), selesai di S34 (tanpa kembali; operator memindahkan robot),
  dengan myAGV tiruan yang menjawab kontrak JSON.

Jalankan: python3 -m pytest tests/test_experiment_flow.py
"""

import json
import os
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'sim', 'fake_ros'))
sys.path.insert(0, os.path.join(ROOT, 'rice_vision'))

import rclpy  # noqa: E402  (shim)
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Int32, String  # noqa: E402

from rice_vision_interfaces.msg import (  # noqa: E402
    Detection, DetectionArray, MissionCommand, MissionResult, MissionStatus)
from rice_vision.collaboration_agent_node import CollaborationAgentNode  # noqa: E402
from rice_vision.agv_mission_bridge_node import AgvMissionBridgeNode, load_area_map  # noqa: E402

TRAY_SEC = 15.0
MAP = os.path.join(ROOT, 'rice_vision', 'config', 'area_map.yaml')


class FakeAgv:
    """myAGV tiruan: menjawab goal sesuai mesin state kontrak §5.3."""

    def __init__(self, node, fail_area=None, ignore_first=0):
        self.x = 0.0
        self.arm = 'STOW'
        self.seen = {}
        self.active = None
        self.log = []          # (seq, area, state, moved, x, arm)
        self.fail_area = fail_area
        self.ignore_left = ignore_first
        self.fb = node.create_publisher(String, '/agv/feedback_json', 10)
        node.create_subscription(String, '/agv/goal_json', self.on_goal, 10)
        node.create_subscription(String, '/agv/area_done_json', self.on_done, 10)

    def send(self, g, state, **kw):
        body = {'m_id': g['m_id'], 'area_id': g['area_id'], 'seq': g['seq'], 'state': state,
                'moved': kw.get('moved', False), 'x_m': self.x, 'lateral_m': 0.0,
                'heading_deg': 0.0, 'dist_m': 0.0, 'arm_pose': self.arm,
                'err_code': kw.get('err', 0), 'err_msg': '', 'stamp_ms': 0}
        self.log.append((g['seq'], g['area_id'], state, body['moved'], self.x, self.arm))
        self.fb.publish(String(data=json.dumps(body)))

    def on_goal(self, msg):
        g = json.loads(msg.data)
        if self.ignore_left > 0:
            self.ignore_left -= 1
            return
        key = (g['m_id'], g['seq'])
        if key in self.seen:
            self.send(g, 'DUPLICATE')
            return
        self.seen[key] = g
        if g.get('reset_origin') and self.active is None:
            self.x = 0.0                     # titik awal = posisi robot yang diletakkan operator
        self.send(g, 'ACCEPTED')
        moved = abs(self.x - g['target_x_m']) > 0.03
        if moved:
            assert self.arm == 'STOW', 'interlock: basis bergerak saat lengan tidak STOW'
            self.send(g, 'MOVING')
            self.x = g['target_x_m']
        self.send(g, 'ARRIVED', moved=moved)
        if g['arm_side'] == 'STOW':
            self.send(g, 'DONE')
            return
        if g['area_id'] == self.fail_area:
            self.send(g, 'FAILED', err=20)
            return
        self.arm = g['arm_side']
        self.send(g, 'ARM_MOVING')
        self.send(g, 'SCAN_READY')
        self.active = g

    def on_done(self, msg):
        d = json.loads(msg.data)
        g = self.active
        if g and d['seq'] == g['seq']:
            self.arm = 'STOW'
            self.send(g, 'ARM_STOWING')
            self.send(g, 'DONE')
            self.active = None


class Rig:
    def __init__(self, agent_params=None, **agv_kw):
        rclpy.reset()
        rclpy.init()
        rclpy.set_log_echo(False)
        ap = {'status_interval_sec': 3.0, 'tray_inspection_interval_sec': TRAY_SEC,
              'detection_grace_sec': 10.0, 'simulate_battery_drain': False,
              'auto_inspect': False}
        ap.update(agent_params or {})
        rclpy.set_parameter_overrides('collaboration_agent_node', ap)
        rclpy.set_parameter_overrides('agv_mission_bridge_node',
                                      {'area_map_file': MAP, 'log_dir': '', 'ack_timeout_s': 0.1})
        self.agent = CollaborationAgentNode()
        self.clock = 1000.0
        self.agent._now = lambda: self.clock
        self.bridge = AgvMissionBridgeNode()
        io = Node('test_io')
        self.agv = FakeAgv(io, **agv_kw)
        self.results, self.statuses, self.triggers = [], [], []
        io.create_subscription(MissionResult, '/mission/result', self.results.append, 10)
        io.create_subscription(MissionStatus, '/mission/status', self.statuses.append, 10)
        io.create_subscription(Int32, '/mission/trigger_tray', self.triggers.append, 10)
        self.cmd_pub = io.create_publisher(MissionCommand, '/mission/command', 10)
        self.det_pub = io.create_publisher(DetectionArray, '/rice_vision/detections', 10)

    def pump(self, t=0.1):
        rclpy.spin_for(t)

    def send(self, m_id, trays=(1, 2, 3, 4), ts=1761200010, cmd='INSPECT'):
        self.cmd_pub.publish(MissionCommand(m_id=m_id, h_id='GH01', cmd=cmd,
                                            trays=list(trays), crit_lvl=1, ts=ts))
        self.pump()

    def inspect_current_area(self):
        d = Detection(class_name='Bibit Padi (Bagus)', confidence=0.9, class_id=0)
        self.det_pub.publish(DetectionArray(detections=[d], count=1))
        self.pump()
        self.clock += TRAY_SEC
        self.agent.on_inspect_timer()
        self.pump(0.2)


class TestAreaMap(unittest.TestCase):
    def test_area_map_file_matches_contract(self):
        m = load_area_map(MAP)
        self.assertEqual(m['areas'][1], {'station': 1, 'side': 'RIGHT'})
        self.assertEqual(m['areas'][2], {'station': 1, 'side': 'LEFT'})
        self.assertEqual(m['areas'][3], {'station': 2, 'side': 'RIGHT'})
        self.assertEqual(m['areas'][4], {'station': 2, 'side': 'LEFT'})
        self.assertLess(m['stations'][1]['x_m'], m['stations'][2]['x_m'])


class TestAgentProtocol(unittest.TestCase):
    def test_same_mid_with_different_ts_is_ignored(self):
        r = Rig()
        r.send('M1')
        r.send('M1', ts=1761200099)  # kirim ulang dengan ts lain -> tidak boleh restart
        logs = [t for _, _, _, t in rclpy.logs()]
        self.assertEqual(len([t for t in logs if 'memproses perintah' in t]), 1)
        self.assertTrue(any('DUP_IGNORED' in t for t in logs))

    def test_other_mid_while_busy_is_rejected(self):
        r = Rig()
        r.send('MA')
        r.send('MB')
        rej = [s for s in r.statuses if s.m_id == 'MB']
        self.assertEqual([(s.st, s.seq) for s in rej], [('REJECTED', 1)])
        self.assertEqual(r.agent.mission_id, 'MA')
        self.assertEqual(r.agent.state, 'IN_PROGRESS')

    def test_legacy_preempt_when_disabled(self):
        r = Rig(agent_params={'reject_when_busy': False})
        r.send('MA')
        r.send('MB')
        self.assertEqual(r.agent.mission_id, 'MB')

    def test_timestamp_ms(self):
        r = Rig(agent_params={'timestamp_ms': True})
        r.send('MA')
        self.assertGreater(r.statuses[-1].ts, 10 ** 12)


class TestP1Ping(unittest.TestCase):
    """P1 naskah: latensi perintah/pelaporan & SRAM saat robot BELUM menjalankan misi."""

    def test_ping_when_idle_answers_idle_without_mission_or_motion(self):
        r = Rig()
        for k in range(1, 4):
            r.send(f'P-{k:02d}', trays=(), ts=1761200010 + k, cmd='PING')
        r.pump(0.3)
        self.assertEqual([(s.m_id, s.st, s.seq) for s in r.statuses],
                         [('P-01', 'IDLE', 1), ('P-02', 'IDLE', 1), ('P-03', 'IDLE', 1)])
        self.assertEqual(r.agent.state, 'IDLE')
        self.assertFalse(r.agent.mission_id)
        self.assertEqual((r.agv.seen, r.agv.log), ({}, []))   # myAGV tidak menerima goal
        self.assertEqual(r.triggers, [])
        self.assertEqual(r.results, [])

    def test_ping_during_mission_is_rejected_and_mission_untouched(self):
        r = Rig()
        r.send('MA')
        seq_before = r.agent.status_seq
        r.send('P-01', trays=(), cmd='PING')
        ping = [s for s in r.statuses if s.m_id == 'P-01']
        self.assertEqual([(s.st, s.seq) for s in ping], [('REJECTED', 1)])
        self.assertEqual((r.agent.mission_id, r.agent.state, r.agent.status_seq),
                         ('MA', 'IN_PROGRESS', seq_before))


class TestStraightAisleMission(unittest.TestCase):
    def test_full_mission_follows_aisle_pattern(self):
        r = Rig()
        r.send('M1')
        for expected_area in (1, 2, 3, 4):
            self.assertEqual(r.triggers[-1].data, expected_area)
            r.inspect_current_area()
        self.assertEqual([x.tray_id for x in r.results], [1, 2, 3, 4])
        self.assertEqual(r.statuses[-1].st, 'COMPLETED')

        arrived = [(a, moved, x, arm) for _, a, st, moved, x, arm in r.agv.log if st == 'ARRIVED']
        # area 1: maju ke S12; area 2: diam; area 3: maju ke S34; area 4: diam; tidak kembali
        r.pump(0.5)
        self.assertEqual([(a, moved, x) for a, moved, x, _ in arrived],
                         [(1, True, 1.2), (2, False, 1.2), (3, True, 2.7), (4, False, 2.7)])
        self.assertEqual(sorted(g['area_id'] for g in r.agv.seen.values()), [1, 2, 3, 4])  # tak ada goal area 0
        self.assertEqual([g['seq'] for g in r.agv.seen.values() if g.get('reset_origin')], [1])
        scan = [(a, arm) for _, a, st, _, _, arm in r.agv.log if st == 'SCAN_READY']
        self.assertEqual(scan, [(1, 'RIGHT'), (2, 'LEFT'), (3, 'RIGHT'), (4, 'LEFT')])
        self.assertEqual(r.agv.x, 2.7)                 # robot diam di stasiun terakhir
        self.assertEqual(r.agv.arm, 'STOW')

    def test_partial_missions_p2(self):
        for trays, last_x in (([1], 1.2), ([1, 2], 1.2), ([1, 2, 3], 2.7)):
            r = Rig()
            r.send('MP', trays=trays)
            for _ in trays:
                r.inspect_current_area()
            stations = [x for _, a, st, moved, x, _ in r.agv.log if st == 'ARRIVED' and moved and a]
            self.assertEqual(max(stations), last_x)
            self.assertEqual(r.agv.x, last_x)          # tidak kembali ke titik awal

    def test_next_run_starts_from_where_operator_placed_robot(self):
        r = Rig()
        r.send('M1')
        for _ in range(4):
            r.inspect_current_area()
        self.assertEqual(r.agv.x, 2.7)
        r.agv.x = 2.7  # operator mengangkat robot ke titik awal; goal pertama misi baru me-reset x
        r.send('M2', trays=(1,))
        r.inspect_current_area()
        first = [g for g in r.agv.seen.values() if g['m_id'] == 'M2'][0]
        self.assertTrue(first['reset_origin'])
        arrived = [(a, moved, x) for seq, a, st, moved, x, _ in r.agv.log if st == 'ARRIVED'][-1]
        self.assertEqual(arrived, (1, True, 1.2))

    def test_goal_resent_with_same_seq_when_no_ack(self):
        r = Rig(ignore_first=1)
        r.send('M1')
        r.pump(0.6)  # ack_timeout 0.1 s -> kirim ulang seq sama
        self.assertEqual(r.triggers[-1].data, 1)
        goals = [e for e in rclpy.logs() if 'kirim ulang' in e[3]]
        self.assertTrue(goals)

    def test_arm_failure_closes_area_as_anomaly_and_continues(self):
        r = Rig(fail_area=2)
        r.send('M1')
        r.inspect_current_area()          # area 1 normal
        r.pump(0.3)
        # area 2 gagal (lengan) -> step_tray -> agent langsung menutup area 2 sebagai UNKNOWN
        self.assertEqual(r.results[1].tray_id, 2)
        self.assertEqual(r.results[1].anom, 1)
        self.assertEqual(r.triggers[-1].data, 3)   # misi lanjut ke S34


if __name__ == '__main__':
    unittest.main()
