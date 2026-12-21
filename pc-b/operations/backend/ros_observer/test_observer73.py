import json
import unittest
from unittest.mock import Mock, patch

import observer as obs


class ObserverTest(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.object(obs, 'reports', {}))
        self.enterContext(patch.object(obs, 'publishers', {}))
        self.enterContext(patch.object(obs, 'counts', {'arm': 0, 'robot': 0}))
        self.enterContext(patch.object(obs, 'fetch_monitor', side_effect=OSError))
        self.enterContext(patch.object(obs, 'urlopen', side_effect=OSError))
        self.clock = self.enterContext(patch.object(obs.time, 'monotonic', return_value=10.0))

    def test_discovery_without_data(self):
        node = Mock()
        node.count_publishers.side_effect = lambda topic: 2 if topic == '/fleet/arm_status' else 0
        obs.refresh_graph(node)
        data = obs.status()
        self.assertEqual(data['ros']['publishers'], {'arm': 2, 'robot': 0})
        self.assertEqual(data['ros']['received']['arm'], 0)
        self.assertIsNone(data['ros']['last_age_s']['arm'])
        self.assertEqual(data['devices'], [])

    def test_expiration_and_return(self):
        arm = obs.ArmStatus(arm_id='jetcobot_aa1f', state='IDLE', error='')
        for _ in range(16):
            obs.receive(arm)
        self.clock.return_value = 10.15
        data = json.loads(json.dumps(obs.status()))
        self.assertEqual(data['ros']['received']['arm'], 16)
        self.assertEqual(data['ros']['last_age_s']['arm'], .15)
        self.assertEqual(data['devices'], [dict(name='jetcobot_aa1f', kind='arm', age=.2, state='IDLE', error='')])
        self.clock.return_value = 13.0
        self.assertFalse(obs.status()['devices'])
        self.assertEqual(obs.status()['ros']['last_age_s']['arm'], 3)
        obs.receive(arm)
        obs.receive(obs.RobotStatus(robot_id='pinky1', state='IDLE', error=''))
        self.assertEqual(len(obs.status()['devices']), 2)
        self.assertEqual(obs.status()['ros']['received'], {'arm': 17, 'robot': 1})
