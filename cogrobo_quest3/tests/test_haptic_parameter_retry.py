"""Adapter settings recover after backend restart without trusting late replies."""
import sys
from pathlib import Path
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from bridge import HapticBridge, LIMITS

class ParameterRetryTests(unittest.TestCase):
    def setUp(self):
        self.a=SimpleNamespace(parameter_future=None,parameter_started=0.,parameters=Mock(),limits=None,limits_at=-100.)
        self.a.parameters.service_is_ready.return_value=True
        self.new=Future();self.a.parameters.call_async.return_value=self.new

    def test_expired_request_retries_and_late_callback_is_ignored(self):
        old=Future();self.a.parameter_future=old;self.a.parameter_started=1.
        with patch('bridge.time.monotonic',return_value=2.):HapticBridge.query_limits(self.a)
        self.assertTrue(old.cancelled());self.a.parameters.remove_pending_request.assert_called_once_with(old)
        values=[SimpleNamespace(type=3,double_value=.01) for _ in LIMITS]
        self.new.set_result(SimpleNamespace(values=values));self.assertIsNotNone(self.a.limits)

    def test_live_request_is_not_replaced(self):
        self.a.parameter_future=Future();self.a.parameter_started=1.
        with patch('bridge.time.monotonic',return_value=1.1):HapticBridge.query_limits(self.a)
        self.a.parameters.call_async.assert_not_called()

    def test_superseded_reply_cannot_refresh_settings(self):
        with patch('bridge.time.monotonic',return_value=1.):HapticBridge.query_limits(self.a)
        self.a.parameter_future=Future()
        self.new.set_result(SimpleNamespace(values=[SimpleNamespace(type=3,double_value=.01) for _ in LIMITS]))
        self.assertIsNone(self.a.limits)

if __name__=='__main__':unittest.main()
