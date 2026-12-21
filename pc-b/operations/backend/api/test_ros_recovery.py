"""Run with python -m unittest test_ros_recovery from backend/api."""
import json
import os
import time
import unittest
from unittest.mock import MagicMock, patch, call

import main


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.dict(os.environ, FRYBOT_ROS_WEB_URL='http://localhost:8080'))
        self.enterContext(patch.multiple(main, FINAL=True, DATA_SOURCE='SIM'))
        self.enterContext(patch.object(main.dashboard, 'layout', {'node': 1}))
        self.ros = self.enterContext(patch.object(main, 'ros_api'))
        db = self.enterContext(patch.object(main, 'db'))
        self.cur = db.return_value.__enter__.return_value.cursor.return_value.__enter__.return_value
        self.links = [dict(web_order_id='1', ros_order_id=7, session='old', visit_id=4),
                      dict(web_order_id='2', ros_order_id=7, session='new', visit_id=4)]
        self.cur.fetchall.side_effect = self.rows

    def rows(self):
        sql = self.cur.execute.call_args.args[0]
        if 'FROM orders o LEFT JOIN' in sql:
            return [dict(order_id=i, visit_id=i, table_id=i, status='ORDERED',
                         data_source='SIM', created_at=None, order_item_id=None) for i in (1, 2)]
        if "operation='order'" in sql:
            return [dict(operation_result=json.dumps(row)) for row in self.links]
        return []

    def state(self):
        return dict(world={'active': True}, rest=dict(now=time.time(), run_id='sim'),
                    fms=dict(now=time.time()))

    def test_restart_with_reused_id(self):
        self.ros.side_effect = [self.state(), dict(session='new'),
                                dict(session='new', visit_id=4, status='COOKING')]
        result = main.web_admin_overview()
        json.dumps(result)
        self.assertTrue(result['ros_connected'])
        self.assertEqual([(o['status'], o['ros_order_id']) for o in result['orders']],
                         [('ORDERED', None), ('COOKING', 7)])
        self.assertEqual([a['code'] for a in result['alarms']], ['ORDER_UNCONFIRMED'])
        self.assertEqual(self.ros.call_args_list.count(call('/api/order-state?order_id=7')), 1)
        writes = [c.args[1][-1] for c in self.cur.execute.call_args_list if c.args[0].startswith('UPDATE')]
        self.assertEqual(writes, ['2', '2'])

    def test_outage_and_reconnect(self):
        self.ros.side_effect = [main.WebError(503, 'RESULT_UNCONFIRMED'), self.state(),
                                dict(session='new'), dict(session='new', visit_id=4, status='READY')]
        offline = main.web_admin_overview()
        self.assertFalse(offline['ros_connected'])
        self.assertEqual(len(offline['orders']), 2)
        self.assertEqual(main.web_admin_overview()['orders'][1]['status'], 'READY')

    def test_mismatch_during_read_and_strict_customer_check(self):
        self.ros.return_value = dict(session='new', visit_id=99, status='COMPLETED')
        orders = [dict(order_id='2', status='ORDERED', data_source='SIM')]
        state = dict(session='new')
        main.sync_ros_order_status(self.cur, orders, overview=state)
        self.assertEqual(state['unconfirmed_orders'], {'2'})
        self.assertEqual(orders[0]['status'], 'ORDERED')
        with self.assertRaises(main.WebError):
            main.sync_ros_order_status(self.cur, orders)

    def test_initializing_does_not_send_commands(self):
        for kind, fms in [('PAUSE', None), ('PAUSE', {}), ('PAUSE', {'now': None}),
                          ('PAUSE', {'now': float('nan')}), ('PAUSE', {'now': time.time()-10}),
                          ('REASSIGN', {'now': time.time()}), ('SET_TABLE_STATUS', {'now': time.time()})]:
            with self.subTest(kind=kind, fms=fms):
                self.ros.reset_mock()
                self.ros.return_value = dict(world={'active': True}, fms=fms)
                req = main.AdminOperationRequest(kind=kind, target_id='1', request_key='test')
                self.assertEqual(main.admin_command(self.cur, req)[0], 'FAILED')
                self.ros.assert_called_once_with('/api/state')

    def test_ready_simulator(self):
        self.ros.side_effect = [self.state(), {'ok': True}]
        req = main.AdminOperationRequest(kind='PAUSE', target_id='pinky1', request_key='test')
        self.assertEqual(main.admin_command(self.cur, req)[0], 'SUCCEEDED')
        self.ros.assert_called_with('/api/admin/operations', dict(command='PAUSE', target='pinky1', arg='admin'))
