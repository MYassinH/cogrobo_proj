#!/usr/bin/env python3
"""Stream Gazebo's authoritative TIAGo link poses to the desktop VR preview."""

import argparse
from contextlib import contextmanager
import fcntl
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import socket
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import SetBool
from strawberry_vision_msgs.msg import FlowerDetectionArray
from rclpy.utilities import remove_ros_args
from flower_assistance import MODES


@contextmanager
def exclusive_stream(destination):
    """Only one local live/demo sender may own a receiver endpoint."""
    host, port = destination
    path = Path(tempfile.gettempdir()) / f"strawberry-vr-{os.getuid()}-{host}-{port}.lock"
    fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "r+") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            owner = lock.read().strip() or "unknown"
            raise RuntimeError(
                f"A VR bridge is already streaming to {host}:{port} (PID {owner}). "
                "Use that bridge, or stop it with Ctrl+C before switching live/demo modes."
            ) from None
        lock.seek(0)
        lock.truncate()
        lock.write(str(os.getpid()))
        lock.flush()
        # Keep the inode after exit: unlinking can let two processes lock different files.
        yield


def visual_frame_names():
    path = Path(get_package_share_directory("strawberry_greenhouse_sim")) / \
        "config/vr_visual_frames.json"
    names = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(names, list) or len(names) != len(set(names)) or \
            not {"base_footprint", "arm_tool_link"}.issubset(names):
        raise ValueError(f"Invalid robot visual frame list: {path}")
    return names


def frame_data(name, xyz, xyzw):
    return {"name": name, "position": [round(value, 6) for value in xyz],
            "rotation": [round(value, 6) for value in xyzw]}


def demo_frames(elapsed):
    """Move a saved whole-robot pose slightly; never command the simulator."""
    shift = 0.02 * math.sin(elapsed)
    return [frame_data(item["name"],
                       [item["position"][0] + shift, *item["position"][1:]],
                       item["rotation"]) for item in saved_demo_pose()]


@lru_cache(maxsize=1)
def saved_demo_pose():
    path = Path(get_package_share_directory("strawberry_greenhouse_sim")) / \
        "config/vr_demo_pose.json"
    frames = json.loads(path.read_text(encoding="utf-8"))
    if {item["name"] for item in frames} != set(visual_frame_names()):
        raise ValueError(f"Demo pose and robot visuals use different frames: {path}")
    return frames


class VrStateBridge(Node):
    def __init__(self, destination, rate, control_port=15044, frame="gazebo_world", vision=True):
        super().__init__("strawberry_vr_state_bridge")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.destination = destination
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rate = rate
        self.fixed_frame = frame
        self.vision = vision
        self.frame_names = visual_frame_names()
        self.sequence = 0
        self.last_warning = 0.0
        self.commands = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.commands.bind(("127.0.0.1", control_port))
        self.commands.setblocking(False)
        self.control_port = self.commands.getsockname()[1]
        self.base_commands = self.create_publisher(Twist, "/key_vel", 10)
        self.tool_commands = self.create_publisher(TwistStamped, "/strawberry/hand_twist", 10)
        self.clutch_commands = self.create_publisher(Bool, "/strawberry/hand_clutch", 10)
        self.mode_requests = self.create_publisher(String, "/strawberry/control_mode_request", 10)
        self.assisted_inputs = self.create_publisher(String, "/strawberry/assisted_input", 10)
        self.mode_state = {"mode":"manual","pending":""}
        self.assistance = None
        self.assistance_at = -100.
        self.assisted_command = None
        self.assisted_was_active = False
        self.create_subscription(String, "/strawberry/control_mode", self.on_control_mode, 10)
        self.create_subscription(String, "/strawberry/assisted_state", self.on_assistance, 10)
        self.haptic_workspace=None;self.haptic_workspace_at=-100.
        self.create_subscription(String,"/strawberry/touchx_status",self.on_haptic_workspace,10)
        self.servo_ready = False
        self.flower_selection = self.create_publisher(Int32, "/flower_vision/select_id", 10)
        self.flowers = None
        self.flowers_received_at = -100.0
        self.selected_flower_id = -1
        self.selection_mode = "auto"
        self.motion = None
        self.motion_received_at = -100.
        self.stop_flower_control = self.create_client(SetBool, "/strawberry/enable_flower_control")
        self.create_subscription(String, "/strawberry/flower_motion_state", self.on_motion, 10)
        self.create_subscription(FlowerDetectionArray, "/flower_vision/flowers", self.on_flowers, 10)
        self.create_subscription(Int32, "/flower_vision/selected_id", self.on_selected_id, 10)
        self.create_subscription(String, "/flower_vision/selection_mode", self.on_selection_mode, 10)
        self.create_subscription(Bool, "/strawberry/servo_ready", self.on_ready, 10)
        self.command_session = None
        self.command_sequence = -1
        self.command_at = -100.0
        self.command = None
        self.command_was_active = False
        self.next_command = 0.0

    def on_ready(self, message):
        self.servo_ready = message.data

    def on_control_mode(self,message):
        try:
            state=json.loads(message.data)
            if state.get('mode') not in MODES or state.get('pending','') not in ('',*MODES): return
        except (ValueError,TypeError,AttributeError): return
        if state.get('mode')!=self.mode_state.get('mode') or state.get('pending'):
            self.stop_controls()
        self.mode_state=state

    def on_assistance(self,message):
        try:
            state=json.loads(message.data)
            if not isinstance(state,dict): return
        except (ValueError,TypeError): return
        self.assistance,self.assistance_at=state,time.monotonic()

    def on_flowers(self, message):
        if message.header.frame_id == self.fixed_frame:
            self.flowers = message
            self.flowers_received_at = time.monotonic()

    def on_haptic_workspace(self,message):
        try:
            value=json.loads(message.data)
            workspace=value.get('workspace') if value.get('ready') else None
            if workspace is not None and not isinstance(workspace,dict):return
            self.haptic_workspace=workspace;self.haptic_workspace_at=time.monotonic()
        except (ValueError,TypeError,AttributeError):return

    def on_selected_id(self, message):
        self.selected_flower_id = message.data

    def on_selection_mode(self, message):
        self.selection_mode = message.data

    def on_motion(self, message):
        try:
            state = json.loads(message.data)
            if not isinstance(state, dict) or not isinstance(state.get("phase"), str):
                return
        except (ValueError, TypeError):
            return
        self.motion, self.motion_received_at = state, time.monotonic()

    @staticmethod
    def bounded_vector(values, limit):
        if not isinstance(values, list) or len(values) != 3:
            raise ValueError("Expected a three-axis tool command")
        values = [float(v) for v in values]
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Non-finite tool command")
        magnitude = math.sqrt(sum(v*v for v in values))
        scale = min(1.0, limit / magnitude) if magnitude else 1.0
        return [v*scale for v in values]

    def accept_command(self, packet, sender, now):
        if not isinstance(packet, dict) or packet.get("version") != 1:
            return
        session = packet.get("session")
        sequence = packet.get("sequence")
        if not isinstance(session, str) or not 1 <= len(session) <= 64 or type(sequence) is not int:
            return
        identity = (sender, session)
        if identity != self.command_session:
            if (self.command is not None or self.assisted_command is not None) and now - self.command_at < .20:
                return
        elif sequence <= self.command_sequence:
            return
        try:
            linear, angular = float(packet["baseLinear"]), float(packet["baseAngular"])
            if not math.isfinite(linear) or not math.isfinite(angular):
                return
            tool = self.bounded_vector(packet["toolLinear"], .15)
            rotation = self.bounded_vector(packet["toolAngular"], .60)
        except (KeyError, TypeError, ValueError, OverflowError):
            return
        if type(packet.get("enabled")) is not bool:
            return
        stop_approach = packet.get("stopFlowerApproach", False)
        if type(stop_approach) is not bool:
            return
        select = packet.get("selectFlower", False)
        if type(select) is not bool:
            return
        requested = packet.get('requestMode') or ''
        start = packet.get('startFlowerApproach',False)
        if requested not in ('',*MODES) or type(start) is not bool:
            return
        assisted = packet.get('assisted',False)
        if type(assisted) is not bool: return
        assisted_input = None
        if assisted:
            try:
                align=packet.get('alignNormal',False); mouse=packet.get('mouseActive',True)
                posture=packet.get('postureOnly',False)
                cylinder=packet.get('cylinderConstraint',False)
                hemisphere=packet.get('hemisphereConstraint',False)
                if type(cylinder) is not bool or type(hemisphere) is not bool or (cylinder and hemisphere):return
                if type(align) is not bool or type(mouse) is not bool or type(posture) is not bool: return
                point=packet['planeTarget']
                if not isinstance(point,list) or len(point)!=3 or not all(math.isfinite(float(v)) for v in point): return
                advance,speed,seen=float(packet['advance']),float(packet['speed']),float(packet['targetLastSeen'])
                if not all(math.isfinite(v) for v in (advance,speed,seen)) or not -1<=advance<=1 or not .005<=speed<=(3.0 if hemisphere else .15): return
                feed_forward=packet.get('feedForwardVelocity')
                if feed_forward is not None:
                    if not hemisphere or not isinstance(feed_forward,list) or len(feed_forward)!=3:return
                    if not all(type(v) in (int,float) and math.isfinite(v) for v in feed_forward):return
                    if math.hypot(*feed_forward)>3.000000001:return
                if type(packet['targetId']) is not int: return
                assisted_input={'enabled':packet['enabled'],'planeTarget':point,'advance':advance,'speed':speed,
                                'targetId':packet['targetId'],'targetLastSeen':seen,'receivedAt':now,
                                'alignNormal':align,'mouseActive':mouse,'postureOnly':posture,
                                'cylinderConstraint':cylinder,'hemisphereConstraint':hemisphere}
                if feed_forward is not None:assisted_input['feedForwardVelocity']=feed_forward
            except (ValueError,TypeError,KeyError): return
        if select:
            flower_id = packet.get("flowerId")
            if not self.vision or type(flower_id) is not int or not -1 <= flower_id <= 2147483647:
                return
            # Selection is independent of enabling manual motion, and only IDs
            # currently advertised by this live bridge may be requested.
            if flower_id >= 0 and (self.flowers is None
                    or now - self.flowers_received_at > 0.5
                    or flower_id not in {flower.id for flower in self.flowers.flowers}):
                return
            self.flower_selection.publish(Int32(data=flower_id))
        self.command_session, self.command_sequence = identity, sequence
        self.command_at = now
        if requested:
            self.stop_controls()
            self.mode_requests.publish(String(data=requested))
            return
        if stop_approach and self.stop_flower_control.service_is_ready():
            self.stop_flower_control.call_async(SetBool.Request(data=False))
        motion_active = self.motion is not None and self.motion.get("trajectoryActive", False)
        if start and self.mode_state['mode']=='autonomous' and not self.mode_state.get('pending') and not motion_active and self.stop_flower_control.service_is_ready():
            self.stop_flower_control.call_async(SetBool.Request(data=True))
        usable = not select and not stop_approach and not start and not motion_active and not self.mode_state.get('pending')
        self.assisted_command = assisted_input if usable and self.mode_state['mode']=='assisted' else None
        self.command = (max(-.20, min(.20, linear)), max(-.6, min(.6, angular)), tool, rotation) if usable and packet["enabled"] and not assisted and self.mode_state['mode']=='manual' else None

    def poll_commands(self):
        now = time.monotonic()
        for _ in range(64):
            try:
                data, sender = self.commands.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                self.accept_command(json.loads(data), sender, now)
            except (ValueError, UnicodeDecodeError):
                continue
        if now < self.next_command:
            return
        self.next_command = now + .05
        assistance = self.assisted_command if now-self.command_at < .20 else None
        if assistance is not None or self.assisted_was_active:
            self.assisted_inputs.publish(String(data=json.dumps(assistance or self.disabled_assistance())))
        self.assisted_was_active = assistance is not None
        active = self.command is not None and now - self.command_at < .20
        if active or self.command_was_active:
            base = Twist()
            tool = TwistStamped()
            tool.header.frame_id = "base_link"
            tool.header.stamp = self.get_clock().now().to_msg()
            if active:
                base.linear.x, base.angular.z, xyz, rpy = self.command
                tool.twist.linear.x, tool.twist.linear.y, tool.twist.linear.z = xyz
                tool.twist.angular.x, tool.twist.angular.y, tool.twist.angular.z = rpy
            self.base_commands.publish(base)
            self.tool_commands.publish(tool)
            clutch = active and any(abs(v)>1e-6 for v in (*xyz, *rpy)) if active else False
            self.clutch_commands.publish(Bool(data=clutch))
        self.command_was_active = active
        if not active:
            self.command = None

    def stop_controls(self):
        if self.assisted_command is not None or self.assisted_was_active:
            self.assisted_inputs.publish(String(data=json.dumps(self.disabled_assistance())))
        self.assisted_command = None
        self.assisted_was_active = False
        if self.command_was_active:
            self.base_commands.publish(Twist())
            tool = TwistStamped()
            tool.header.frame_id = "base_link"
            tool.header.stamp = self.get_clock().now().to_msg()
            self.tool_commands.publish(tool)
            self.clutch_commands.publish(Bool(data=False))
        self.command = None
        self.command_was_active = False

    @staticmethod
    def disabled_assistance():
        return {'enabled':False,'planeTarget':[0.,0.,0.],'advance':0.,'speed':.03,'targetId':-1,'targetLastSeen':0.}


    def collect_frames(self):
        frames = []
        for name in self.frame_names:
            try:
                transform = self.buffer.lookup_transform(self.fixed_frame, name, Time())
                stamp = Time.from_msg(transform.header.stamp)
                age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
                if stamp.nanoseconds == 0 or not -0.1 <= age <= 0.5:
                    continue
            except TransformException:
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            frames.append(frame_data(name, (translation.x, translation.y, translation.z),
                                     (rotation.x, rotation.y, rotation.z, rotation.w)))
        return frames

    def flower_state(self):
        now_s = self.get_clock().now().nanoseconds / 1e9
        stream_fresh = self.flowers is not None and time.monotonic() - self.flowers_received_at <= 0.5
        flowers = []
        for flower in self.flowers.flowers if stream_fresh else []:
            p, q = flower.contact_pose.position, flower.contact_pose.orientation
            s, a = flower.standoff_pose.position, flower.approach_direction
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w, s.x, s.y, s.z,
                      a.x, a.y, a.z, flower.last_seen, flower.pose_quality)
            if not all(math.isfinite(value) for value in values):
                continue
            flowers.append({"id": flower.id, "name": f"track_{flower.id}", "stage": flower.stage,
                            "position": [p.x, p.y, p.z], "normal": [-a.x, -a.y, -a.z],
                            "standoff": [s.x, s.y, s.z],"diameter":float(flower.diameter),
                            "fresh": -0.1 <= now_s - flower.last_seen <= 0.5})
        motion = self.motion if time.monotonic() - self.motion_received_at <= .6 else None
        return {"vision": self.vision, "flowersFresh": stream_fresh, "motion": motion,
                "controlMode":self.mode_state['mode'],"modePending":self.mode_state.get('pending',''),
                "assistance":self.assistance if time.monotonic()-self.assistance_at <= .5 else None,
                "workspace":(getattr(self,'haptic_workspace',None) if getattr(self,'haptic_workspace',None) is not None and time.monotonic()-getattr(self,'haptic_workspace_at',-100.)<=.5
                             else (motion or {}).get('workspace')),
                "flowers": flowers, "selectedFlowerId": self.selected_flower_id if stream_fresh else -1,
                "selectionMode": self.selection_mode, "fixedFrame": self.fixed_frame}

    def send(self, frames, demo=False):
        self.sequence += 1
        packet = {"version": 1, "sequence": self.sequence, "demo": demo,
                  "frames": frames, "controls": True, "controlPort": self.control_port,
                  "servoReady": self.servo_ready, **self.flower_state()}
        self.socket.sendto(json.dumps(packet, separators=(",", ":")).encode("utf-8"),
                           self.destination)

    def run(self):
        interval = 1.0 / self.rate
        next_send = time.monotonic()
        self.get_logger().info(f"VR state stream -> {self.destination[0]}:{self.destination[1]}")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=min(0.02, interval))
            self.poll_commands()
            now = time.monotonic()
            if now < next_send:
                continue
            next_send = now + interval
            frames = self.collect_frames()
            names = {item["name"] for item in frames}
            if "base_footprint" in names and "arm_tool_link" in names:
                self.send(frames)
            elif now - self.last_warning > 5.0:
                self.get_logger().warn(f"Waiting for fresh {self.fixed_frame} -> base_footprint and arm_tool_link TF")
                self.last_warning = now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="Unity computer IPv4 address")
    parser.add_argument("--port", type=int, default=15045)
    parser.add_argument("--rate", type=float, default=20.0, help="Packets per wall second")
    parser.add_argument("--demo", action="store_true", help="Send a synthetic robot for editor setup")
    parser.add_argument("--control-port", type=int, default=15044)
    parser.add_argument("--frame", default="gazebo_world")
    parser.add_argument("--vision", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if not 1 <= args.port <= 65535 or not 1 <= args.control_port <= 65535 or not 1 <= args.rate <= 60:
        parser.error("Port must be 1..65535 and rate must be 1..60 Hz")
    try:
        destination = (socket.gethostbyname(args.host), args.port)
    except socket.gaierror as error:
        parser.error(f"Could not resolve destination: {error}")
    try:
        with exclusive_stream(destination):
            run_bridge(args, destination)
    except (RuntimeError, OSError) as error:
        parser.exit(1, str(error) + "\n")


def run_bridge(args, destination):
    if args.demo:
        output = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        started = time.monotonic()
        sequence = 0
        print(f"DEMO VR state stream -> {args.host}:{args.port}; no robot commands")
        try:
            while True:
                sequence += 1
                packet = {"version": 1, "sequence": sequence, "demo": True,
                          "frames": demo_frames(time.monotonic() - started)}
                output.sendto(json.dumps(packet, separators=(",", ":")).encode("utf-8"),
                              destination)
                time.sleep(1.0 / args.rate)
        except KeyboardInterrupt:
            pass
        finally:
            output.close()
        return
    rclpy.init()
    node = VrStateBridge(destination, args.rate, args.control_port, args.frame, args.vision)
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_controls()
        node.commands.close()
        node.socket.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
