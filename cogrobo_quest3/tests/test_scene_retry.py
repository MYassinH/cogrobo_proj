"""Collision readiness may only follow a confirmed scene response."""
import sys
from pathlib import Path
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock
import unittest
sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
from register_beds import SceneUpdate, bed_object, same_bed_geometry
from moveit_msgs.srv import ApplyPlanningScene
import copy

class SceneRetryTests(unittest.TestCase):
    def setUp(self):
        self.client=Mock();self.first=Future();self.client.call_async.return_value=self.first
        self.update=SceneUpdate(self.client)

    def test_pending_request_does_not_claim_success(self):
        self.update.start(object(),1.)
        self.assertIsNone(self.update.poll(1.1))
        self.assertIs(self.update.future,self.first)

    def test_expired_reply_is_removed_and_can_be_retried(self):
        self.update.start(object(),1.)
        self.assertEqual(self.update.poll(1.21),SceneUpdate.EXPIRED)
        self.assertTrue(self.first.cancelled())
        self.client.remove_pending_request.assert_called_once_with(self.first)
        fresh=Future();self.client.call_async.return_value=fresh
        self.update.start(object(),1.22);self.assertIsNone(self.update.poll(1.23))
        fresh.set_result(SimpleNamespace(success=True))
        self.assertIs(self.update.poll(1.24),True)

    def test_rejection_is_reported_as_false(self):
        self.update.start(object(),1.)
        self.first.set_result(SimpleNamespace(success=False))
        self.assertIs(self.update.poll(1.1),False)

    def test_service_exception_cannot_enable_readiness(self):
        self.update.start(object(),1.)
        self.first.set_exception(RuntimeError('service lost'))
        self.assertIs(self.update.poll(1.1),False)

    def test_a_second_request_cannot_replace_a_live_one(self):
        self.update.start(object(),1.)
        with self.assertRaises(RuntimeError):self.update.start(object(),1.1)

class SceneGeometryTests(unittest.TestCase):
    def request(self):
        request=ApplyPlanningScene.Request()
        request.scene.world.collision_objects=[bed_object('left',1.55,0.,0.,0.),bed_object('right',-1.55,0.,0.,0.)]
        return request

    def test_only_confirmed_geometry_can_be_reused(self):
        client=Mock();future=Future();client.call_async.return_value=future
        update=SceneUpdate(client);request=self.request()
        self.assertFalse(update.matches(request))
        update.start(request,0.);self.assertFalse(update.matches(request))
        future.set_result(SimpleNamespace(success=True));update.poll(.1)
        self.assertTrue(update.matches(request))

    def test_small_correction_is_bounded_by_padding(self):
        request=self.request();other=copy.deepcopy(request)
        other.scene.world.collision_objects[0].primitive_poses[0].position.x+=1e-6
        self.assertTrue(same_bed_geometry(request,other))
        other.scene.world.collision_objects[0].primitive_poses[0].position.x+=.001
        self.assertFalse(same_bed_geometry(request,other))

    def test_rotation_of_long_box_requires_update(self):
        request=self.request();other=copy.deepcopy(request)
        import math
        q=other.scene.world.collision_objects[0].primitive_poses[0].orientation
        q.z=math.sin(1e-3);q.w=math.cos(1e-3)
        self.assertFalse(same_bed_geometry(request,other))

    def test_rejection_and_expiry_invalidate_confirmation(self):
        for expired in (False,True):
            client=Mock();future=Future();client.call_async.return_value=future
            request=self.request();update=SceneUpdate(client,confirmed=request)
            update.start(request,0.)
            if not expired:future.set_result(SimpleNamespace(success=False))
            update.poll(.3)
            self.assertFalse(update.matches(request))

    def test_changed_shape_or_frame_cannot_reuse_confirmation(self):
        request=self.request()
        for field in ('shape','frame'):
            other=copy.deepcopy(request);obj=other.scene.world.collision_objects[0]
            if field=='shape':obj.primitives[0].dimensions[0]+=.01
            else:obj.header.frame_id='other'
            self.assertFalse(same_bed_geometry(request,other))

if __name__=='__main__':unittest.main()
