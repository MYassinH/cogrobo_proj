"""A missing Gazebo reply must not stall fresh localization indefinitely."""
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock
from strawberry_flower_vision.nodes.gazebo_localizer_node import GazeboLocalizer

class LocalizerRetryTests(unittest.TestCase):
    def setUp(self):
        self.n=object.__new__(GazeboLocalizer);n=self.n
        n.pending=None;n.pending_since=0;n.request_timeout=.1
        n.entity='tiago';n.reference='world';n.base_frame='base_footprint'
        n.service_name='/get_entity_state'
        n.client=Mock();n.client.service_is_ready.return_value=True
        self.next=Future();n.client.call_async.return_value=self.next
        n.get_clock=Mock();n.get_clock.return_value.now.return_value.nanoseconds=1_000_000_000
        n.get_logger=Mock();n.publish_ready=Mock();n.queue=Mock()

    def test_lost_reply_is_removed_cancelled_and_retried(self):
        n=self.n;old=Future();n.pending=old;n.pending_since=800_000_000
        n.tick()
        n.client.remove_pending_request.assert_called_once_with(old)
        self.assertTrue(old.cancelled());self.assertIs(n.pending,self.next)
        self.assertEqual(n.pending_since,1_000_000_000)
        n.publish_ready.assert_called_once()

    def test_fresh_pending_reply_is_not_replaced(self):
        n=self.n;old=Future();n.pending=old;n.pending_since=950_000_000
        n.tick();n.client.call_async.assert_not_called()
        n.client.remove_pending_request.assert_not_called();self.assertIs(n.pending,old)

    def test_late_response_cannot_clear_new_request_or_publish_old_data(self):
        n=self.n;n.pending=self.next;late=Future();late.set_result(Mock())
        n.on_state(late)
        self.assertIs(n.pending,self.next);n.queue.add.assert_not_called()

    def test_current_reply_preserves_its_measurement_stamp(self):
        from geometry_msgs.msg import Pose
        from builtin_interfaces.msg import Time
        n=self.n;pose=Pose();pose.orientation.w=1.;stamp=Time(sec=1,nanosec=123)
        self.next.set_result(SimpleNamespace(success=True,state=SimpleNamespace(pose=pose),header=SimpleNamespace(stamp=stamp)))
        n.pending=self.next;n.on_state(self.next)
        self.assertIsNone(n.pending)
        args=n.queue.add.call_args.args
        self.assertIs(args[0][1],stamp);self.assertIs(args[2],stamp)

    def test_clock_reset_discards_old_request(self):
        n=self.n;old=Future();n.pending=old;n.pending_since=2_000_000_000
        n.tick();self.assertTrue(old.cancelled());self.assertIs(n.pending,self.next)

    def test_missing_service_cannot_create_fake_pose(self):
        n=self.n;n.client.service_is_ready.return_value=False
        n.tick();n.client.call_async.assert_not_called();n.queue.add.assert_not_called()

    def test_fresh_ground_truth_skips_service_round_trip(self):
        n=self.n;n.last_ground_truth=950_000_000;n.tick()
        n.client.call_async.assert_not_called();n.publish_ready.assert_called_once()

    def test_ground_truth_keeps_real_stamp_and_rejects_wrong_frame(self):
        from nav_msgs.msg import Odometry
        n=self.n;message=Odometry();message.header.frame_id='world';message.child_frame_id='base_footprint'
        message.header.stamp.sec=1;message.pose.pose.orientation.w=1.
        n.on_ground_truth(message)
        self.assertEqual(n.last_ground_truth,1_000_000_000)
        self.assertIs(n.queue.add.call_args.args[2],message.header.stamp)
        n.queue.reset_mock();message.header.frame_id='unrelated';n.on_ground_truth(message)
        n.queue.add.assert_not_called()

    def test_late_service_reply_cannot_replace_newer_stream_sample(self):
        from geometry_msgs.msg import Pose
        from builtin_interfaces.msg import Time
        n=self.n;n.last_measurement=2_000_000_000
        pose=Pose();pose.orientation.w=1.;n.enqueue_pose(pose,Time(sec=1))
        n.queue.add.assert_not_called()

    def test_stale_ground_truth_cannot_suppress_service_fallback(self):
        from nav_msgs.msg import Odometry
        n=self.n;message=Odometry();message.header.frame_id='world';message.child_frame_id='base_footprint'
        message.header.stamp.nanosec=500_000_000;n.on_ground_truth(message);n.tick()
        n.queue.add.assert_not_called();n.client.call_async.assert_called_once()

    def test_clock_reset_clears_measurement_ordering_and_queued_old_poses(self):
        n=self.n;n.last_tick=2_000_000_000;n.last_measurement=2_000_000_000;n.last_ground_truth=2_000_000_000
        n.tick()
        self.assertEqual(n.last_measurement,-1);self.assertEqual(n.last_ground_truth,-1)
        n.queue.items.clear.assert_called_once();n.client.call_async.assert_called_once()

if __name__=='__main__':unittest.main()
