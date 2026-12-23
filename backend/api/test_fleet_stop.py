"""No network or robot access."""
import os
import time
import unittest
from unittest.mock import patch

from fastapi import HTTPException
from starlette.requests import Request
from pydantic import ValidationError
import fleet_stop as stop


class FleetStopTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.dict(os.environ, FRYBOT_DATA_SOURCE='REAL',
                                    FRYBOT_ROS_WEB_URL='http://127.0.0.1:8180',
                                    FRYBOT_SIM_ADMIN='0', FRYBOT_WEB_SIMULATION='0'))
        self.now = time.time()
        self.state = dict(rest=dict(run_id='hardware73_test'), world=None,
                          fms=dict(now=self.now, all_stopped=False, all_stop_kept=['pinky2']))
        self.io = self.enterContext(patch.object(stop, 'exchange', return_value=self.state))
        self.request = Request(dict(type='http', headers=[(b'content-type', b'application/json'),
                               (b'host', b'localhost:5173'), (b'origin', b'http://localhost:5173'),
                               (b'x-admin-token', b'test')]))

    def cmd(self, command='ESTOP', **changes):
        args = dict(command=command, observed_at=self.now, source='REAL', run_id='hardware73_test')
        return stop.Command(**{**args, **changes})

    def test_both_payloads(self):
        for command, arg in [('ESTOP', 'admin'), ('RESUME', '')]:
            self.state['fms']['all_stopped'] = command == 'RESUME'
            self.io.side_effect = [self.state, {'ok': True}]
            self.assertTrue(stop.operate(self.cmd(command), self.request)['ok'])
            self.io.assert_called_with('/api/admin/operations',
                                       dict(command=command, target='ALL', arg=arg), 'test')

    def test_kept(self):
        self.assertEqual(stop.snapshot()['kept'], ['pinky2'])

    def test_reject_bad_inputs(self):
        for bad in [dict(command='GO_HOME'), dict(target='pinky1'), dict(arg='extra')]:
            with self.assertRaises(ValidationError):
                self.cmd(**bad)

    def test_no_resume_until_stopped_or_after_session_change(self):
        for c in [self.cmd('RESUME'), self.cmd(source='SIM'), self.cmd(run_id='other')]:
            with self.assertRaises(HTTPException):
                stop.operate(c, self.request)
        self.state['fms']['all_stopped'] = True
        with self.assertRaises(HTTPException):
            stop.operate(self.cmd('RESUME', observed_at=self.now-10), self.request)
        self.assertTrue(all(a.args == ('/api/state',) for a in self.io.call_args_list))

    def test_untrusted_state(self):
        for changes in [dict(world={'sim': True}), dict(read_only=True), dict(fms={}),
                        dict(fms=dict(now=self.now-10, all_stopped=False))]:
            self.io.return_value = {**self.state, **changes}
            with self.assertRaises(HTTPException):
                stop.operate(self.cmd(), self.request)
        self.assertEqual(self.io.call_count, 4)

    def test_denial_and_no_retry(self):
        self.io.side_effect = [self.state, dict(ok=False, message='denied')]
        with self.assertRaises(HTTPException) as e:
            stop.operate(self.cmd(), self.request)
        self.assertEqual(e.exception.detail, 'denied')
        self.assertEqual(self.io.call_count, 2)

    def test_cross_origin(self):
        self.request.scope['headers'][2] = (b'origin', b'https://other.example')
        with self.assertRaises(HTTPException):
            stop.operate(self.cmd(), self.request)
        self.io.assert_not_called()
