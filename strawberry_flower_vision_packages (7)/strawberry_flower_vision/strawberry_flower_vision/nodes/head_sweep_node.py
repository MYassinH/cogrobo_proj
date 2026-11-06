"""Sweep TIAGo's head over a pan/tilt grid, to collect varied views for the dataset.

Run it while ``dataset_recorder`` is running. The head returns to the start tilt
used by the team's launch (-0.65 rad) at the end.

    ros2 run strawberry_flower_vision head_sweep --ros-args -p pans:="[-0.6, -0.3, 0.0, 0.3, 0.6]"
"""

import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from tqdm import tqdm
from trajectory_msgs.msg import JointTrajectoryPoint


class HeadSweep(Node):
    def __init__(self):
        super().__init__("flower_head_sweep")
        p = self.declare_parameter
        self.pans = [float(v) for v in p("pans", [-0.6, -0.3, 0.0, 0.3, 0.6]).value]
        self.tilts = [float(v) for v in p("tilts", [-0.35, -0.55, -0.75, -0.95]).value]
        self.move_time = float(p("move_time_s", 1.5).value)
        self.dwell = float(p("dwell_s", 1.0).value)
        self.final = [float(v) for v in p("final_pose", [0.0, -0.65]).value]
        self.client = ActionClient(self, FollowJointTrajectory, "/head_controller/follow_joint_trajectory")

    def move(self, pan, tilt):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["head_1_joint", "head_2_joint"]
        point = JointTrajectoryPoint()
        point.positions = [pan, tilt]
        point.time_from_start.sec = int(self.move_time)
        point.time_from_start.nanosec = int((self.move_time % 1) * 1e9)
        goal.trajectory.points = [point]
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn(f"Head goal ({pan:.2f}, {tilt:.2f}) rejected")
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=self.move_time + 10.0)
        return result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED

    def run(self):
        if not self.client.wait_for_server(timeout_sec=20.0):
            self.get_logger().error("Head controller action not available")
            return 1
        grid = [(pan, tilt) for tilt in self.tilts
                for pan in (self.pans if self.tilts.index(tilt) % 2 == 0 else reversed(self.pans))]
        for pan, tilt in tqdm(grid, desc="head sweep"):
            self.move(pan, tilt)
            end = time.monotonic() + self.dwell
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
        self.move(*self.final)
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = HeadSweep()
    try:
        code = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
