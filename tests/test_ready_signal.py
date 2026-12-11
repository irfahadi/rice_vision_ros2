"""Sinyal kesiapan agent untuk autostart (sink_bridge_node.ready_topic)."""

import json
import os
import sys
import unittest
from unittest.mock import MagicMock

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'sim', 'fake_ros'))
sys.path.insert(0, os.path.join(ROOT, 'rice_vision'))

import rclpy
from rice_vision.sink_bridge_node import SinkBridgeNode
from rice_vision.collaboration_agent_node import CollaborationAgentNode


class TestReadySignal(unittest.TestCase):
    def setUp(self):
        rclpy.reset()
        rclpy.init()
        rclpy.set_log_echo(False)
        rclpy.set_parameter_overrides('sink_bridge_node', {
            'transport': 'none', 'greenhouse_id': 'GH01',
            'ready_topic': 'gh01/agent/online', 'robot_id': 'RB01'})

    def tearDown(self):
        rclpy.shutdown()

    def _bridge(self):
        b = SinkBridgeNode()
        b.mqtt_client = MagicMock()
        b.is_connected = True
        return b

    def _last(self, b):
        args, kw = b.mqtt_client.publish.call_args
        return args[0], json.loads(args[1]), kw

    def test_not_ready_without_agent_then_ready(self):
        b = self._bridge()
        b._publish_ready()
        topic, p, kw = self._last(b)
        self.assertEqual(topic, 'gh01/agent/online')
        self.assertFalse(p['ready'])
        self.assertTrue(kw['retain'])

        agent = CollaborationAgentNode()   # berlangganan /mission/command
        b._publish_ready()
        _, p, _ = self._last(b)
        self.assertTrue(p['ready'])
        self.assertEqual(p['r_id'], 'RB01')

        n = b.mqtt_client.publish.call_count
        b._publish_ready()                 # tidak berubah -> tidak terbit ulang
        self.assertEqual(b.mqtt_client.publish.call_count, n)
        agent.destroy_node()
        b.destroy_node()

    def test_disabled_by_default(self):
        rclpy.set_parameter_overrides('sink_bridge_node', {'transport': 'none'})
        b = SinkBridgeNode()
        self.assertEqual(b.ready_topic, '')
        b.destroy_node()


if __name__ == '__main__':
    unittest.main()
