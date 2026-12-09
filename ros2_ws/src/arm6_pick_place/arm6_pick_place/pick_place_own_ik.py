"""
pick_place_own_ik.py  -  Version A: the robot is driven by OUR math.

Nothing from MoveIt here. The node:
  1. reads where the arm is now (/joint_states)
  2. plans the whole pick-and-place with arm_model.py
     (closed-form IK + straight lines + quintic timing)
  3. sends each segment to arm_controller as a FollowJointTrajectory action
  4. opens / closes the gripper between segments with gripper_controller

Run (after `ros2 launch arm6_gazebo sim.launch.py`):
    ros2 launch arm6_pick_place pick_place_own_ik.launch.py
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration

from arm6_pick_place import arm_model as am

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
FINGERS = ["left_finger_joint", "right_finger_joint"]
SEND_EVERY = 5          # planner samples every 10 ms -> send one point every 50 ms


def to_duration(t):
    return Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


class PickPlaceOwnIK(Node):
    def __init__(self):
        super().__init__("pick_place_own_ik")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.q_now = None
        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)

    def on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            self.q_now = np.array([pos[j] for j in ARM_JOINTS])

    # ---------- helpers ----------
    def send(self, client, goal, label):
        """Send one action goal and block until it is finished."""
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"{label}: controller action server not available")
        handle_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, handle_future)
        handle = handle_future.result()
        if not handle.accepted:
            raise RuntimeError(f"{label}: goal rejected")
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        code = result_future.result().result.error_code
        self.get_logger().info(f"{label}: done (error_code={code})")

    def move_arm(self, seg):
        traj = JointTrajectory(joint_names=ARM_JOINTS)
        idx = list(range(SEND_EVERY, len(seg["t"]), SEND_EVERY))
        if idx[-1] != len(seg["t"]) - 1:
            idx.append(len(seg["t"]) - 1)          # always include the final point
        last = len(seg["t"]) - 1
        for i in idx:
            # The joint_trajectory_controller rejects a goal whose last point is not
            # exactly at rest. Straight-line segments end with ~1e-5 rad/s of numerical
            # noise from the Jacobian, so the final velocity is forced to zero.
            vel = [0.0] * len(ARM_JOINTS) if i == last else seg["qd"][i].tolist()
            traj.points.append(JointTrajectoryPoint(
                positions=seg["q"][i].tolist(),
                velocities=vel,
                time_from_start=to_duration(float(seg["t"][i]))))
        goal = FollowJointTrajectory.Goal(trajectory=traj)
        self.send(self.arm, goal, f"arm  | {seg['name']}")

    def move_gripper(self, opening, label):
        traj = JointTrajectory(joint_names=FINGERS)
        traj.points.append(JointTrajectoryPoint(positions=[opening, opening], time_from_start=to_duration(1.0)))
        self.send(self.grip, FollowJointTrajectory.Goal(trajectory=traj), f"grip | {label}")

    # ---------- the task ----------
    def run(self):
        self.get_logger().info("Waiting for /joint_states ...")
        while rclpy.ok() and self.q_now is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        # If the arm is not at home yet, go there first (smooth joint move)
        if np.abs(self.q_now - am.Q_HOME).max() > 0.01:
            t, q, qd, _, _ = am.joint_segment(self.q_now, am.Q_HOME, 3.0)
            self.move_arm(dict(name="go home", t=t, q=q, qd=qd))

        self.move_gripper(am.GRIPPER_OPEN, "open")
        segments = am.plan_pick_place(dt=0.01)
        self.get_logger().info(f"Planned {len(segments)} segments with our own IK")

        gripper = am.GRIPPER_OPEN
        for seg in segments:
            self.move_arm(seg)
            if seg["gripper"] != gripper:              # gripper changes AFTER the move
                gripper = seg["gripper"]
                self.move_gripper(gripper, "close" if gripper == am.GRIPPER_CLOSED else "open")
        self.get_logger().info("Pick and place finished!")


def main():
    rclpy.init()
    node = PickPlaceOwnIK()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
