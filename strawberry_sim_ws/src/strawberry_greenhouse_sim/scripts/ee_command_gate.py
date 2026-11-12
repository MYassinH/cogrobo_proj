#!/usr/bin/env python3
"""Require a live clutch and clamp Cartesian speeds before MoveIt Servo."""

import math
import time
import json

import rclpy
from geometry_msgs.msg import TwistStamped
from control_msgs.msg import JointJog
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from action_msgs.srv import CancelGoal
from rclpy.clock import Clock, ClockType
from flower_assistance import ModeSwitch
from assisted_protocol import decode_command,JOINT_NAMES


INPUT_TIMEOUT = 0.20  # Wall seconds; still stops if the simulator clock pauses.
MAX_LINEAR = 0.15  # m/s; matches the keyboard slider maximum.
MAX_ANGULAR = 0.60  # rad/s; matches the keyboard slider maximum.


class CommandGate(Node):
    def __init__(self):
        super().__init__("strawberry_ee_command_gate")
        self.publisher = self.create_publisher(TwistStamped, "/strawberry/servo_twist", 10)
        self.joint_publisher = self.create_publisher(JointJog,"/strawberry/servo_joint_jog",10)
        self.assisted_atomic=None;self.assisted_atomic_seen=False;self.atomic_generated=-1.
        self.output_route='twist';self.route_quiet=0
        self.create_subscription(String,'/strawberry/assisted_command',self.on_assisted_atomic,10)
        self.ready_publisher = self.create_publisher(Bool, "/strawberry/servo_ready", 10)
        self.mode_publisher = self.create_publisher(Bool, "/strawberry/flower_control_enabled", 10)
        self.control_mode_publisher = self.create_publisher(String, "/strawberry/control_mode", 10)
        self.mode_switch = ModeSwitch()
        self.create_subscription(String, "/strawberry/control_mode_request", self.on_mode_request, 10)
        self.interlock_ack = self.create_publisher(String, "/strawberry/flower_interlock_ack", 10)
        self.create_subscription(String, "/strawberry/flower_motion_state", self.on_motion_state, 10)
        self.cancel_motion = self.create_client(CancelGoal, "/execute_trajectory/_action/cancel_goal")
        self.stop_execution = self.create_publisher(String, "/trajectory_execution_event", 10)
        self.trajectory_active = False
        self.motion_goal_id, self.motion_session = "", ""
        self.motion_at, self.last_cancel_at = 0., 0.
        self.create_subscription(TwistStamped, "/strawberry/hand_twist", self.on_twist, 10)
        self.create_subscription(Bool, "/strawberry/hand_clutch", self.on_clutch, 10)
        self.create_subscription(TwistStamped, "/strawberry/flower_twist", self.on_flower_twist, 10)
        self.create_subscription(Bool, "/strawberry/flower_clutch", self.on_flower_clutch, 10)
        self.create_subscription(TwistStamped, "/strawberry/assisted_twist", self.on_assisted_twist, 10)
        self.create_subscription(Bool, "/strawberry/assisted_clutch", self.on_assisted_clutch, 10)
        self.assisted_twist = None
        self.assisted_twist_at = self.assisted_clutch_at = 0.
        self.assisted_clutch = False
        self.create_service(SetBool, "/strawberry/enable_flower_control", self.set_flower_control)
        self.start_client = self.create_client(Trigger, "/servo_node/start_servo")
        self.start_future = None
        self.servo_ready = False
        self.last_twist = None
        self.last_twist_at = 0.0
        self.clutch = False
        self.last_clutch_at = 0.0
        self.flower_twist = None
        self.flower_twist_at = 0.0
        self.flower_clutch = False
        self.flower_clutch_at = 0.0
        self.flower_enabled = False
        self.halt_remaining = 0
        self.create_timer(0.05, self.publish_command, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(1.0, self.ensure_servo_started)

    def ensure_servo_started(self):
        if self.servo_ready and not self.start_client.service_is_ready():
            self.servo_ready = False
            self.get_logger().error("MoveIt Servo service disappeared; hand commands are disabled")
        if self.servo_ready or self.start_future is not None:
            return
        if self.start_client.wait_for_service(timeout_sec=0.0):
            self.start_future = self.start_client.call_async(Trigger.Request())
            self.start_future.add_done_callback(self.on_servo_started)

    def on_servo_started(self, future):
        self.start_future = None
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().error(f"Could not start MoveIt Servo: {error}")
            return
        self.servo_ready = bool(result.success)
        if self.servo_ready:
            self.get_logger().info("MoveIt Servo started; hand commands are enabled")
        else:
            self.get_logger().error(f"MoveIt Servo rejected start: {result.message}")

    def on_twist(self, message):
        if self.valid_twist(message):
            self.last_twist = message
            self.last_twist_at = time.monotonic()

    def valid_twist(self, message):
        if message.header.frame_id != "base_link":
            self.get_logger().warn("Rejected twist: expected base_link frame", throttle_duration_sec=5.0)
            return False
        values = (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
                  message.twist.angular.x, message.twist.angular.y, message.twist.angular.z)
        if not all(math.isfinite(value) for value in values):
            return False
        return True

    def on_clutch(self, message):
        self.clutch = message.data
        self.last_clutch_at = time.monotonic()

    def on_flower_twist(self, message):
        if self.valid_twist(message):
            self.flower_twist = message
            self.flower_twist_at = time.monotonic()

    def on_flower_clutch(self, message):
        self.flower_clutch = message.data
        self.flower_clutch_at = time.monotonic()

    def on_assisted_twist(self, message):
        if self.valid_twist(message):
            self.assisted_twist, self.assisted_twist_at = message, time.monotonic()

    def on_assisted_clutch(self, message):
        self.assisted_clutch, self.assisted_clutch_at = message.data, time.monotonic()

    def on_assisted_atomic(self,message):
        try:command=decode_command(message.data,time.monotonic())
        except (ValueError,KeyError,TypeError):return
        if command['generatedAt']<self.atomic_generated:return
        self.atomic_generated=command['generatedAt']
        self.assisted_atomic_seen=True;self.assisted_atomic=command

    def clear_inputs(self):
        self.last_twist = self.flower_twist = self.assisted_twist = None
        self.clutch = self.flower_clutch = self.assisted_clutch = False
        self.assisted_atomic=None
        self.halt_remaining = 4

    def on_mode_request(self, message):
        try:
            self.mode_switch.request(message.data, time.monotonic())
        except ValueError:
            return
        # Publish disabled until the old execution is terminal and Servo resumes.
        self.flower_enabled = False
        self.clear_inputs()

    def on_motion_state(self, message):
        try:
            state = json.loads(message.data)
            active, session, goal = state["trajectoryActive"], state["session"], state["goalId"]
            if type(active) is not bool or not isinstance(session, str) or not isinstance(goal, str):
                return
            if (session and len(bytes.fromhex(session)) != 16) or (goal and len(bytes.fromhex(goal)) != 16):
                return
        except (ValueError, TypeError, KeyError):
            return
        if self.trajectory_active and session != self.motion_session:
            # A replacement controller cannot unlock an unfinished goal it does
            # not own. The watchdog cancels the old goal and stays fail-closed.
            return
        self.trajectory_active, self.motion_session, self.motion_goal_id = active, session, goal
        self.motion_at = time.monotonic()
        if active:
            # Clear manual/Servo input before acknowledging trajectory ownership.
            self.clear_inputs()
        self.interlock_ack.publish(String(data=session + ":" + goal))

    def watch_motion(self, now):
        if not self.trajectory_active or now - self.motion_at <= .6:
            return
        # Remain locked until an explicit non-active state arrives. Cancel only
        # this controller's exact goal UUID; never issue a cancel-all request.
        if self.motion_goal_id and now - self.last_cancel_at > .5 and self.cancel_motion.service_is_ready():
            request = CancelGoal.Request()
            request.goal_info.goal_id.uuid = list(bytes.fromhex(self.motion_goal_id))
            self.cancel_motion.call_async(request)
            self.stop_execution.publish(String(data="stop"))
            self.last_cancel_at = now
        self.get_logger().error("Flower motion heartbeat lost; execution cancelled and manual arm input locked",
                                throttle_duration_sec=5.0)

    def set_flower_control(self, request, response):
        self.flower_enabled = bool(request.data)
        # Preserve the existing explicit start/stop service. Selecting Autonomous
        # via M only chooses the mode; its Start button invokes this service.
        self.mode_switch.mode = "autonomous" if request.data else "manual"
        self.mode_switch.pending = ""
        # A mode change requires fresh twist and clutch messages. No old input
        # from either source may resume motion after switching modes.
        self.clear_inputs()
        response.success = True
        response.message = "Flower control enabled" if self.flower_enabled else "Hand control enabled"
        return response

    def publish_command(self):
        now = time.monotonic()
        self.watch_motion(now)
        if self.mode_switch.advance(now, self.trajectory_active, self.servo_ready):
            self.clear_inputs()
        output = TwistStamped()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = "base_link"
        joint=JointJog();joint.header=output.header;joint.joint_names=list(JOINT_NAMES);joint.velocities=[0.]*7
        if self.flower_enabled:
            clutch, source_message = self.flower_clutch, self.flower_twist
            twist_at, clutch_at = self.flower_twist_at, self.flower_clutch_at
        elif self.mode_switch.mode == "assisted":
            clutch, source_message = self.assisted_clutch, self.assisted_twist
            twist_at, clutch_at = self.assisted_twist_at, self.assisted_clutch_at
        elif self.mode_switch.mode == "manual":
            clutch, source_message = self.clutch, self.last_twist
            twist_at, clutch_at = self.last_twist_at, self.last_clutch_at
        else:
            clutch, source_message, twist_at, clutch_at = False, None, 0., 0.
        active = (not self.mode_switch.pending and self.servo_ready and not self.trajectory_active and clutch and source_message is not None
                  and now - twist_at < INPUT_TIMEOUT
                  and now - clutch_at < INPUT_TIMEOUT)
        atomic_source=self.mode_switch.mode=='assisted' and self.assisted_atomic_seen and not self.flower_enabled
        route='twist'
        if atomic_source:
            command=self.assisted_atomic
            active=bool(command and command['enabled'] and now-command['receivedAt']<INPUT_TIMEOUT and
                        now-command['generatedAt']<INPUT_TIMEOUT and not self.mode_switch.pending and
                        self.servo_ready and not self.trajectory_active)
            if active:
                route=command['kind']
                if route=='joint':joint.velocities=[float(v) for v in command['values']]
                else:
                    source_message=TwistStamped()
                    source_message.twist.linear.x,source_message.twist.linear.y,source_message.twist.linear.z=map(float,command['values'][:3])
                    source_message.twist.angular.x,source_message.twist.angular.y,source_message.twist.angular.z=map(float,command['values'][3:])
        if active and route!=self.output_route:
            self.output_route=route;self.route_quiet=2;self.halt_remaining=4
        if self.route_quiet:
            self.route_quiet-=1;active=False
        if active:
            if route=='twist':
                source=source_message.twist
                values=(source.linear.x,source.linear.y,source.linear.z,source.angular.x,source.angular.y,source.angular.z)
                active=atomic_source or any(abs(value)>1e-6 for value in values)
        if active and route=='twist':
            for part, limit in (("linear", MAX_LINEAR), ("angular", MAX_ANGULAR)):
                vector = getattr(source, part)
                magnitude = math.sqrt(vector.x ** 2 + vector.y ** 2 + vector.z ** 2)
                scale = min(1.0, limit / magnitude) if magnitude else 1.0
                target = getattr(output.twist, part)
                target.x, target.y, target.z = vector.x * scale, vector.y * scale, vector.z * scale
        if active:self.halt_remaining = 4
        publish = active or self.halt_remaining > 0
        if not active and self.halt_remaining > 0:
            self.halt_remaining -= 1
        if publish:
            if not active:joint.velocities=[0.]*7
            # Servo prioritises Twist, so clear the other input every cycle.
            self.joint_publisher.publish(joint)
            self.publisher.publish(output)
        ready = Bool()
        ready.data = self.servo_ready and not self.trajectory_active
        self.ready_publisher.publish(ready)
        self.mode_publisher.publish(Bool(data=self.flower_enabled))
        self.control_mode_publisher.publish(String(data=json.dumps({"mode":self.mode_switch.mode,
            "pending":self.mode_switch.pending,"automaticEnabled":self.flower_enabled})))


def main():
    rclpy.init()
    node = CommandGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
