"""Adapter misi Jetson -> myAGV (kontrak KONTRAK_MISI_JETSON_MYAGV.md, repo tesis).

Pola gerak screenhouse 4 area:
  titik awal --maju lurus--> S12 (tengah area 1 & 2): lengan pindai KANAN (area 1) lalu KIRI (area 2)
             --maju lurus--> S34 (tengah area 3 & 4): KANAN (area 3) lalu KIRI (area 4)
  Misi selesai di stasiun terakhir dengan lengan STOW. Robot TIDAK kembali sendiri: operator
  memindahkannya ke titik awal sebelum run berikutnya. Goal pertama setiap misi membawa
  reset_origin=true sehingga myAGV menjadikan posisinya saat itu x = 0.

Adapter menerjemahkan setiap area dari Collaboration Agent menjadi satu goal myAGV
(posisi sepanjang lorong `target_x_m` + pose lengan `arm_side`) dan memicu inspeksi
agent (`/mission/trigger_tray`) hanya setelah myAGV melapor SCAN_READY.

Transport ke myAGV memakai varian JSON kontrak (std_msgs/String) supaya bisa dijembatani
ke ROS 1 tanpa kompilasi ulang dan tidak membutuhkan paket pesan tambahan:
  Jetson -> myAGV : /agv/goal_json, /agv/area_done_json, /agv/cancel_json
  myAGV  -> Jetson: /agv/feedback_json, /agv/heartbeat_json

Agent wajib dijalankan dengan auto_inspect:=false.
"""

import json
import os
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Int32, String

try:
    from rice_vision_interfaces.msg import (
        MissionCommand as RosMissionCommand,
        MissionResult as RosMissionResult,
        MissionStatus as RosMissionStatus,
    )
    HAVE_CUSTOM_MSGS = True
except ImportError:  # pragma: no cover
    HAVE_CUSTOM_MSGS = False
    RosMissionCommand = RosMissionResult = RosMissionStatus = None

try:
    from sensor_msgs.msg import BatteryState
except ImportError:  # pragma: no cover
    BatteryState = None

TERMINAL_MISSION = ('COMPLETED', 'ABORTED', 'FAILED', 'ERROR')
# Galat yang ditutup sebagai anomali area lalu misi lanjut (kontrak §5.5 / §6.3)
AREA_ERRORS = (10, 11, 12, 20, 21, 50)
# Galat yang menghentikan misi (robot dibiarkan di tempat, operator menangani)
CRITICAL_ERRORS = (22, 30, 40)

DEFAULT_AREA_MAP = {
    'stations': {0: {'name': 'START', 'x_m': 0.0}, 1: {'name': 'S12', 'x_m': 1.20},
                 2: {'name': 'S34', 'x_m': 2.70}},
    'areas': {1: {'station': 1, 'side': 'RIGHT'}, 2: {'station': 1, 'side': 'LEFT'},
              3: {'station': 2, 'side': 'RIGHT'}, 4: {'station': 2, 'side': 'LEFT'}},
}


def load_area_map(path: str) -> Dict:
    """Baca area_map.yaml. Kunci dinormalkan ke int; sisi lengan ke huruf besar."""
    if path and os.path.exists(path):
        import yaml  # PyYAML tersedia di setiap instalasi ROS 2
        with open(path, 'r', encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    else:
        raw = DEFAULT_AREA_MAP
    stations = {int(k): {'name': str(v.get('name', k)), 'x_m': float(v['x_m'])}
                for k, v in raw.get('stations', {}).items()}
    areas = {int(k): {'station': int(v['station']), 'side': str(v['side']).upper()}
             for k, v in raw.get('areas', {}).items()}
    if 0 not in stations:
        stations[0] = {'name': 'START', 'x_m': 0.0}
    for a, spec in areas.items():
        if spec['station'] not in stations:
            raise ValueError(f'area {a} menunjuk stasiun {spec["station"]} yang tidak ada')
        if spec['side'] not in ('RIGHT', 'LEFT'):
            raise ValueError(f'area {a}: side harus RIGHT/LEFT, bukan {spec["side"]}')
    return {'stations': stations, 'areas': areas}


class AgvMissionBridgeNode(Node):
    def __init__(self):
        super().__init__('agv_mission_bridge_node')
        self.declare_parameter('area_map_file', '')
        self.declare_parameter('ack_timeout_s', 2.0)
        self.declare_parameter('max_goal_retries', 3)
        self.declare_parameter('max_speed_mps', 0.15)
        self.declare_parameter('home_speed_mps', 0.10)
        self.declare_parameter('nav_timeout_s', 60.0)
        self.declare_parameter('sweep_points', 1)
        # false (bawaan): robot berhenti di stasiun terakhir; operator memindahkannya ke titik awal.
        # true hanya untuk uji manual: setelah misi tuntas kirim goal area 0 (titik awal, lengan STOW).
        self.declare_parameter('home_after_mission', False)
        # goal pertama tiap misi membawa reset_origin=true (titik awal = posisi robot saat misi dimulai)
        self.declare_parameter('reset_origin_on_start', True)
        self.declare_parameter('bridge_battery', True)
        self.declare_parameter('greenhouse_id', 'GH01')   # h_id wajib pada ABORT ke agent
        self.declare_parameter('log_dir', os.path.expanduser('~/expkit_logs'))

        map_file = str(self.get_parameter('area_map_file').value)
        self.area_map = load_area_map(map_file)
        if not map_file:
            self.get_logger().warn('area_map_file kosong: memakai peta bawaan (S12=1.20 m, S34=2.70 m). '
                                   'UKUR di lokasi dan isi config/area_map.yaml!')
        self.ack_timeout = float(self.get_parameter('ack_timeout_s').value)
        self.max_retries = int(self.get_parameter('max_goal_retries').value)
        self.max_speed = float(self.get_parameter('max_speed_mps').value)
        self.home_speed = float(self.get_parameter('home_speed_mps').value)
        self.nav_timeout = float(self.get_parameter('nav_timeout_s').value)
        self.sweep_points = max(1, int(self.get_parameter('sweep_points').value))
        self.home_after = bool(self.get_parameter('home_after_mission').value)
        self.reset_origin_on_start = bool(self.get_parameter('reset_origin_on_start').value)
        self.bridge_battery = bool(self.get_parameter('bridge_battery').value)
        self.h_id = str(self.get_parameter('greenhouse_id').value or 'GH01')
        log_dir = str(self.get_parameter('log_dir').value)
        self._log_file = None
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                self._log_file = open(os.path.join(log_dir, time.strftime('agv_%Y-%m-%d.jsonl')), 'a',
                                      buffering=1, encoding='utf-8')
            except OSError as exc:
                self.get_logger().warn(f'log JSONL nonaktif: {exc}')

        # ---- state ----
        self.m_id = ''
        self.area_total = 0
        self.seq = 0
        self.sent_areas = set()
        self.goal: Optional[Dict] = None      # goal aktif
        self.pending_area: Optional[int] = None
        self.home_requested = False
        self.mission_terminal = False
        self.last_station_x = 0.0
        self.agv_state = {}

        # ---- ROS ----
        self.goal_pub = self.create_publisher(String, '/agv/goal_json', 10)
        self.done_pub = self.create_publisher(String, '/agv/area_done_json', 10)
        self.cancel_pub = self.create_publisher(String, '/agv/cancel_json', 10)
        self.trigger_pub = self.create_publisher(Int32, '/mission/trigger_tray', 10)
        self.step_pub = self.create_publisher(Empty, '/mission/step_tray', 10)
        self.cmd_pub = (self.create_publisher(RosMissionCommand, '/mission/command', 10)
                        if HAVE_CUSTOM_MSGS else None)
        self.bat_pub = (self.create_publisher(BatteryState, '/battery_state', 10)
                        if (BatteryState is not None and self.bridge_battery) else None)

        if HAVE_CUSTOM_MSGS:
            self.create_subscription(RosMissionStatus, '/mission/status', self._on_status_msg, 10)
            self.create_subscription(RosMissionResult, '/mission/result', self._on_result_msg, 10)
        else:  # pragma: no cover
            self.create_subscription(String, '/mission/status/raw', self._on_status_raw, 10)
            self.create_subscription(String, '/mission/result/raw', self._on_result_raw, 10)
        self.create_subscription(String, '/agv/feedback_json', self._on_feedback, 50)
        self.create_subscription(String, '/agv/heartbeat_json', self._on_heartbeat, 10)
        self.create_timer(0.2, self._on_timer)
        self.get_logger().info(
            'Adapter myAGV siap. Peta: ' + ', '.join(
                f'area {a}->{self.area_map["stations"][s["station"]]["name"]}/{s["side"]}'
                for a, s in sorted(self.area_map['areas'].items())))

    # ------------------------------------------------------------------ util
    def _now(self) -> float:
        return time.time()

    def _log(self, ev: str, **fields):
        rec = {'t_ms': int(self._now() * 1000), 'ev': ev, 'm_id': self.m_id}
        rec.update(fields)
        if self._log_file:
            self._log_file.write(json.dumps(rec, ensure_ascii=False) + '\n')

    def _pub_json(self, pub, body: Dict):
        msg = String()
        msg.data = json.dumps(body, separators=(',', ':'))
        pub.publish(msg)

    # --------------------------------------------------------------- mission
    def _reset_mission(self, m_id: str):
        self.m_id = m_id
        self.seq = 0
        self.sent_areas = set()
        self.goal = None
        self.pending_area = None
        self.home_requested = False
        self.mission_terminal = False
        self.get_logger().info(f'Misi baru {m_id}: robot mulai dari titik awal (diletakkan operator)')
        self._log('mission_start')

    def _goal_active(self) -> bool:
        return self.goal is not None and self.goal['state'] not in ('DONE', 'FAILED', 'CANCELLED')

    def _send_goal(self, area_id: int):
        if area_id == 0:
            station_id, x, side, speed = 0, self.area_map['stations'][0]['x_m'], 'STOW', self.home_speed
        else:
            spec = self.area_map['areas'].get(area_id)
            if spec is None:
                self.get_logger().error(f'Area {area_id} tidak ada di area_map: ditutup sebagai anomali')
                self._log('unmapped_area', area_id=area_id)
                self.step_pub.publish(Empty())
                return
            station_id, side, speed = spec['station'], spec['side'], self.max_speed
            x = self.area_map['stations'][station_id]['x_m']
            if x < self.last_station_x - 1e-6:
                self.get_logger().warn(f'NON_MONOTONIC_ORDER: area {area_id} membuat robot mundur')
                self._log('non_monotonic_order', area_id=area_id)
            self.sent_areas.add(area_id)
        self.seq += 1
        body = {
            'm_id': self.m_id, 'area_id': int(area_id), 'seq': self.seq,
            'area_index': len(self.sent_areas) if area_id else 0,
            'area_total': int(self.area_total), 'station_id': int(station_id),
            'target_x_m': round(float(x), 3), 'arm_side': side,
            'sweep_points': self.sweep_points if area_id else 1,
            'max_speed_mps': float(speed), 'nav_timeout_s': float(self.nav_timeout),
            'crit_lvl': 1, 'stamp_ms': int(self._now() * 1000),
        }
        if self.seq == 1 and self.reset_origin_on_start:
            body['reset_origin'] = True
        self.goal = {'area_id': area_id, 'seq': self.seq, 'body': body, 'sent_at': self._now(),
                     'retries': 0, 'acked': False, 'state': 'SENT', 'triggered': False,
                     'x': float(x)}
        self._pub_json(self.goal_pub, body)
        self.get_logger().info(
            f'goal seq={self.seq} area={area_id} stasiun={station_id} x={x:.2f} lengan={side}')
        self._log('goal', area_id=area_id, seq=self.seq, station_id=station_id, target_x_m=x,
                  arm_side=side)

    def _advance(self):
        """Kirim goal berikutnya bila goal aktif sudah selesai."""
        if self._goal_active():
            return
        if self.pending_area is not None:
            area, self.pending_area = self.pending_area, None
            self._send_goal(area)
        elif self.mission_terminal and self.home_after and not self.home_requested:
            self.home_requested = True
            self._send_goal(0)
        elif self.mission_terminal and not self.home_requested:
            self.home_requested = True   # tandai sekali saja
            self.get_logger().info(f'Misi {self.m_id} selesai; robot diam di x={self.last_station_x:.2f} m. '
                                   'Pindahkan ke titik awal sebelum run berikutnya.')
            self._log('mission_finished', x_m=self.last_station_x)

    # ------------------------------------------------------- agent callbacks
    def _on_status_msg(self, msg):
        self.handle_status(msg.m_id, msg.st, int(msg.cur_tray))

    def _on_status_raw(self, msg):  # pragma: no cover
        d = json.loads(msg.data)
        self.handle_status(d.get('m_id', ''), d.get('st', ''), int(d.get('cur_tray', 0)))

    def handle_status(self, m_id: str, st: str, cur_tray: int):
        st = (st or '').upper()
        if st == 'IN_PROGRESS':
            if m_id != self.m_id:
                if self._goal_active() and not self.mission_terminal:
                    # agent sudah menolak misi lain (REJECTED), jadi ini tidak seharusnya terjadi
                    self.get_logger().warn(f'IN_PROGRESS {m_id} saat goal {self.m_id} masih aktif')
                self._reset_mission(m_id)
            if cur_tray > 0 and cur_tray not in self.sent_areas and self.pending_area != cur_tray:
                if self._goal_active():
                    self.pending_area = cur_tray
                else:
                    self._send_goal(cur_tray)
        elif st in TERMINAL_MISSION and m_id == self.m_id and not self.mission_terminal:
            self.mission_terminal = True
            self._log('mission_terminal', st=st)
            if st in ('ABORTED', 'FAILED', 'ERROR') and self._goal_active():
                self._pub_json(self.cancel_pub, {'m_id': self.m_id, 'reason': 'ABORT',
                                                 'stamp_ms': int(self._now() * 1000)})
                self._log('cancel_sent')
            self._advance()
        # status lain (REJECTED milik m_id lain, PAUSED, dst.) tidak mengubah gerak robot

    def _on_result_msg(self, msg):
        self.handle_result(msg.m_id, int(msg.tray_id))

    def _on_result_raw(self, msg):  # pragma: no cover
        d = json.loads(msg.data)
        self.handle_result(d.get('m_id', ''), int(d.get('tray_id', d.get('area_id', 0))))

    def handle_result(self, m_id: str, tray_id: int):
        g = self.goal
        if m_id != self.m_id or g is None or g['area_id'] != tray_id:
            return
        if g['state'] in ('FAILED', 'CANCELLED'):
            return  # hasil UNKNOWN dari step_tray setelah galat; lengan sudah aman
        self._pub_json(self.done_pub, {'m_id': self.m_id, 'area_id': tray_id, 'seq': g['seq'],
                                       'stamp_ms': int(self._now() * 1000)})
        self._log('area_done', area_id=tray_id, seq=g['seq'])

    # -------------------------------------------------------- myAGV feedback
    def _on_feedback(self, msg):
        try:
            fb = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn('feedback_json bukan JSON')
            return
        self.handle_feedback(fb)

    def handle_feedback(self, fb: Dict):
        g = self.goal
        if g is None or fb.get('m_id') != self.m_id or int(fb.get('seq', -1)) != g['seq']:
            return
        state = str(fb.get('state', '')).upper()
        self._log('feedback', area_id=g['area_id'], seq=g['seq'], state=state,
                  x_m=fb.get('x_m'), lateral_m=fb.get('lateral_m'),
                  heading_deg=fb.get('heading_deg'), arm_pose=fb.get('arm_pose'),
                  moved=fb.get('moved'), err_code=fb.get('err_code', 0))
        if state in ('ACCEPTED', 'MOVING', 'ARRIVED', 'ARM_MOVING', 'SCAN_READY', 'ARM_STOWING',
                     'DONE', 'DUPLICATE'):
            g['acked'] = True
        if state == 'DUPLICATE':
            return
        if state == 'BUSY':
            self.get_logger().warn(f'myAGV BUSY untuk goal seq={g["seq"]}; akan dikirim ulang')
            g['acked'] = False
            return
        if state == 'ARRIVED':
            self.last_station_x = g['x']
        if state == 'SCAN_READY' and not g['triggered'] and g['area_id'] > 0:
            g['triggered'] = True
            out = Int32()
            out.data = int(g['area_id'])
            self.trigger_pub.publish(out)
            self._log('trigger_tray', area_id=g['area_id'], seq=g['seq'])
        if state == 'FAILED':
            self._handle_failure(int(fb.get('err_code', 0)), str(fb.get('err_msg', '')))
            return
        if state in ('DONE', 'CANCELLED'):
            g['state'] = state
            if g['area_id'] == 0 and state == 'DONE':
                self.last_station_x = 0.0
                self.get_logger().info(f'Robot kembali di titik awal (misi {self.m_id} tuntas)')
                self._log('home_reached')
            self._advance()
            return
        g['state'] = state

    def _handle_failure(self, code: int, text: str):
        g = self.goal
        g['state'] = 'FAILED'
        self.get_logger().error(f'myAGV FAILED area={g["area_id"]} kode={code} {text}')
        self._log('failed', area_id=g['area_id'], seq=g['seq'], err_code=code)
        if code in CRITICAL_ERRORS:
            self.home_requested = True  # jangan kembali otomatis; operator menangani
            if self.cmd_pub is not None:
                cmd = RosMissionCommand()
                cmd.m_id, cmd.h_id, cmd.cmd = self.m_id, self.h_id, 'ABORT'
                cmd.trays, cmd.crit_lvl, cmd.ts = [], 1, int(self._now())
                self.cmd_pub.publish(cmd)
            return
        if g['area_id'] > 0:
            # agent menutup area ini sebagai UNKNOWN/anom=1 lalu lanjut ke area berikut
            self.step_pub.publish(Empty())
        self._advance()

    def _on_heartbeat(self, msg):
        try:
            hb = json.loads(msg.data)
        except ValueError:
            return
        self.agv_state = hb
        # bat_pct < 0 = baterai tidak diketahui (executor tanpa /battery_state). Jangan diteruskan:
        # executor juga berlangganan /battery_state, dan -1 % terbaca sebagai baterai kritis.
        if self.bat_pub is not None and hb.get('bat_pct') is not None and float(hb['bat_pct']) >= 0:
            b = BatteryState()
            b.percentage = float(hb['bat_pct']) / 100.0
            self.bat_pub.publish(b)

    # ---------------------------------------------------------------- timer
    def _on_timer(self):
        g = self.goal
        if g is None or g['acked'] or g['state'] in ('DONE', 'FAILED', 'CANCELLED'):
            return
        if self._now() - g['sent_at'] < self.ack_timeout:
            return
        if g['retries'] < self.max_retries:
            g['retries'] += 1
            g['sent_at'] = self._now()
            self._pub_json(self.goal_pub, g['body'])  # payload identik (seq sama)
            self.get_logger().warn(f'ACK goal seq={g["seq"]} tidak datang; kirim ulang #{g["retries"]}')
            self._log('goal_retry', area_id=g['area_id'], seq=g['seq'], retry=g['retries'])
        else:
            self._handle_failure(11, 'tanpa ACK dari myAGV')


def main(args=None):
    rclpy.init(args=args)
    node = AgvMissionBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
