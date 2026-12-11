"""P2 dengan executor myAGV ASLI mode simulasi (mycobot_280_pi_scanner: MissionExecutor + SimArm +
SimBase), seperti yang dijalankan `experiment_mission.launch.py agv_sim:=true` di Jetson.

Butuh repo mycobot_280_pi_scanner di sebelah repo ini (atau env MYCOBOT_REPO); bila tidak ada, dilewati.
"""

import json
import os
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
MYCOBOT = os.environ.get('MYCOBOT_REPO', os.path.join(ROOT, '..', 'mycobot_280_pi_scanner'))
sys.path.insert(0, os.path.join(ROOT, 'sim', 'fake_ros'))
sys.path.insert(0, os.path.join(ROOT, 'rice_vision'))
sys.path.insert(0, MYCOBOT)

from std_msgs.msg import String  # noqa: E402

try:
    from mycobot_280_pi_scanner.agv_executor_core import MissionExecutor  # noqa: E402
    from mycobot_280_pi_scanner.arm_driver import SimArm  # noqa: E402
    from mycobot_280_pi_scanner.base_driver import SimBase  # noqa: E402
    HAVE_EXEC = True
except ImportError:
    HAVE_EXEC = False

from test_experiment_flow import Rig  # noqa: E402


class SimAgv:
    """Jembatan topik JSON <-> MissionExecutor (pengganti agv_executor_node, jam simulasi)."""

    def __init__(self, node):
        self.t = 0.0
        self.fb = node.create_publisher(String, '/agv/feedback_json', 50)
        self.log = []
        self.arm, self.base = SimArm(), SimBase()
        self.exe = MissionExecutor(self.arm, self.base, self._emit)
        node.create_subscription(String, '/agv/goal_json', lambda m: self.exe.on_goal(json.loads(m.data), self.t), 10)
        node.create_subscription(String, '/agv/area_done_json',
                                 lambda m: self.exe.on_area_done(json.loads(m.data), self.t), 10)

    def _emit(self, body):
        self.log.append((body['area_id'], body['state'], body['x_m'], body['arm_pose'], self.t))
        self.fb.publish(String(data=json.dumps(body)))

    def step(self, dt=0.05):
        self.t += dt
        self.arm.update(self.t)
        self.base.update(self.t)
        self.exe.step(self.t)


@unittest.skipUnless(HAVE_EXEC, 'repo mycobot_280_pi_scanner tidak ditemukan')
class TestP2WithSimExecutor(unittest.TestCase):
    def test_four_areas_scanned_with_sim_arm_and_base(self):
        import rclpy
        from rclpy.node import Node
        r = Rig()
        r.agv.ignore_left = 10 ** 6        # myAGV tiruan bawaan Rig dibungkam; yang menjawab executor asli
        agv = SimAgv(Node('sim_agv'))
        r.send('MSIM')
        done = []
        for _ in range(20000):                            # maks 1000 s simulasi
            agv.step()
            rclpy.spin_once(timeout_sec=0)
            if r.triggers and len(done) < len(r.triggers):
                done.append(r.triggers[-1].data)
                r.inspect_current_area()
            if len(r.results) == 4 and r.statuses and r.statuses[-1].st == 'COMPLETED':
                break
        self.assertEqual([x.tray_id for x in r.results], [1, 2, 3, 4])
        self.assertEqual(r.statuses[-1].st, 'COMPLETED')
        scan = [(a, arm) for a, st, _, arm, _ in agv.log if st == 'SCAN_READY']
        self.assertEqual(scan, [(1, 'RIGHT'), (2, 'LEFT'), (3, 'RIGHT'), (4, 'LEFT')])
        arrived = [(a, x) for a, st, x, _, _ in agv.log if st == 'ARRIVED']
        self.assertEqual([a for a, _ in arrived], [1, 2, 3, 4])
        for (_, x), target in zip(arrived, (1.2, 1.2, 2.7, 2.7)):   # toleransi posisi executor 3 cm
            self.assertLessEqual(abs(x - target), 0.031)
        self.assertLessEqual(abs(agv.base.x - 2.7), 0.031)   # tidak kembali ke START
        for _ in range(400):                              # beri waktu lengan kembali STOW (DONE)
            if (4, 'DONE') in [(a, st) for a, st, _, _, _ in agv.log]:
                break
            agv.step()
            rclpy.spin_once(timeout_sec=0)
        self.assertEqual(agv.arm.pose_name, 'STOW')
        t_scan = [t for a, st, _, _, t in agv.log if st == 'SCAN_READY']
        self.assertGreater(t_scan[0], 8.0)                  # 1,2 m pada 0,15 m/s + gerak lengan


if __name__ == '__main__':
    unittest.main()
