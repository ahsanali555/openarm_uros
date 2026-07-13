import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import threading
import time
import math

from std_msgs.msg import Bool
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# ===== CONFIGURATION =====
BUTTON_TOPIC = '/button_event'   # published by the STM32 micro-ROS node
MOVE_DURATION = 3.0               # seconds, matches gesture node's timing
HOLD_TIME = 1.0                   # seconds to settle before accepting next press


class ButtonBridgeNode(Node):
    def __init__(self):
        super().__init__('button_bridge_node')

        # ---- State ----
        self.busy = False
        self.at_target = False   # False = at home, True = at target pose

        # ---- Action clients (identical pattern to gesture_serial_node.py) ----
        self.right_client = ActionClient(
            self, FollowJointTrajectory,
            '/right_joint_trajectory_controller/follow_joint_trajectory')

        self.left_client = ActionClient(
            self, FollowJointTrajectory,
            '/left_joint_trajectory_controller/follow_joint_trajectory')

        self.right_gripper_client = ActionClient(
            self, GripperCommand, '/right_gripper_controller/gripper_cmd')

        self.left_gripper_client = ActionClient(
            self, GripperCommand, '/left_gripper_controller/gripper_cmd')

        self.get_logger().info("Waiting for action servers...")
        self.right_client.wait_for_server()
        self.left_client.wait_for_server()
        self.right_gripper_client.wait_for_server()
        self.left_gripper_client.wait_for_server()
        self.get_logger().info("Action servers ready.")

        # ---- Subscriber to the micro-ROS button topic ----
        # This topic is exposed by micro_ros_agent once the STM32 firmware connects —
        # no custom serial parsing needed, it behaves like any other ROS 2 publisher.
        self.button_sub = self.create_subscription(
            Bool, BUTTON_TOPIC, self.on_button_event, 10)

        self.get_logger().info(f"Listening for button presses on {BUTTON_TOPIC}")

    # =========================
    # BUTTON EVENT HANDLING
    # =========================
    def on_button_event(self, msg: Bool):
        if not msg.data:
            return  # firmware only publishes True pulses, but guard anyway

        if self.busy:
            self.get_logger().debug("Button press ignored — robot is busy")
            return

        self.busy = True
        thread = threading.Thread(target=self.execute_toggle, daemon=True)
        thread.start()

    def execute_toggle(self):
        target_state = not self.at_target
        pose_name = "TARGET" if target_state else "HOME"
        self.get_logger().info(f"Button pressed → moving to {pose_name} pose")

        right_deg, left_deg, right_grip, left_grip = self.get_pose(target_state)

        if right_deg is not None:
            self.send_trajectory(self.right_client, self.deg_list_to_rad(right_deg),
                                  "right", MOVE_DURATION)
        if left_deg is not None:
            self.send_trajectory(self.left_client, self.deg_list_to_rad(left_deg),
                                  "left", MOVE_DURATION)
        if right_grip is not None:
            self.send_gripper_command(self.right_gripper_client, right_grip, effort=5.0)
        if left_grip is not None:
            self.send_gripper_command(self.left_gripper_client, left_grip, effort=5.0)

        # Wait for motion to finish, matching gesture node's blocking-sleep approach
        time.sleep(MOVE_DURATION + HOLD_TIME)

        self.at_target = target_state
        self.busy = False
        self.get_logger().info(f"Reached {pose_name} pose. Ready for next press.")

    # =========================
    # POSE DEFINITIONS — EDIT THESE FOR YOUR OPENARM
    # =========================
    def get_pose(self, target_state: bool):
        """
        Returns (right_pose_deg, left_pose_deg, right_gripper, left_gripper)
        for either the HOME pose (target_state=False) or TARGET pose (target_state=True).

        Joint order per arm (7 DOF): [joint1 ... joint7], matches
        openarm_{arm}_joint1..7 as used in gesture_serial_node.py.
        """
        HOME = {
            "right": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "left":  [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "right_gripper": 0.0,
            "left_gripper": 0.0,
        }

        # TODO: replace with your actual desired "pre-defined location"
        TARGET = {
            "right": [20, 20, 0.0, 120, 0.0, 0.0, 20],
            "left":  [-20, -20, 0.0, 120, 0.0, 0.0, -20],
            "right_gripper": 0.0,
            "left_gripper": 0.0,
        }

        pose = TARGET if target_state else HOME
        return (pose["right"], pose["left"], pose["right_gripper"], pose["left_gripper"])

    # =========================
    # SEND TRAJECTORY (identical to gesture_serial_node.py)
    # =========================
    def send_trajectory(self, client, positions, arm, duration=3.0):
        traj = JointTrajectory()
        traj.joint_names = [f"openarm_{arm}_joint{i}" for i in range(1, 8)]

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        traj.points.append(point)

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = traj
        client.send_goal_async(goal_msg)

    def send_gripper_command(self, client, position, effort):
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = effort
        client.send_goal_async(goal_msg)

    def deg_list_to_rad(self, deg_list):
        return [math.radians(x) for x in deg_list]


def main(args=None):
    rclpy.init(args=args)
    node = ButtonBridgeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
