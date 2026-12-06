import time
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup
)

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from pick_and_place_interfaces.action import PickAndPlace

from .kinematics import (
    inverse_kinematics,
    get_end_effector_position
)


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__('pick_and_place_server')

        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        self.gripper_joint_names = [
            'left_finger_joint',
            'right_finger_joint'
        ]

        self.current_positions = {}

        self.action_group = MutuallyExclusiveCallbackGroup()
        self.joint_group = ReentrantCallbackGroup()

        self.joint_subscriber = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.joint_group
        )

        self.trajectory_publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.gripper_publisher = self.create_publisher(
            JointTrajectory,
            '/gripper_controller/joint_trajectory',
            10
        )

        self.action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            callback_group=self.action_group
        )

        self.get_logger().info(
            'Pick and Place Action Server is ready!'
        )

    def joint_state_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.current_positions[name] = position

    def get_pose_angles(self, pose):
        x = pose.position.x
        y = pose.position.y
        z = pose.position.z

        q = pose.orientation

        sin_pitch = 2.0 * (q.w * q.y - q.z * q.x)
        sin_pitch = max(-1.0, min(1.0, sin_pitch))

        phi = math.asin(sin_pitch)

        return x, y, z, phi

    def publish_joint_target(self, joint_angles):
        msg = JointTrajectory()

        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = list(joint_angles)
        point.time_from_start.sec = 2

        msg.points.append(point)

        self.trajectory_publisher.publish(msg)

    def publish_gripper_target(self, positions):
        msg = JointTrajectory()

        msg.joint_names = self.gripper_joint_names

        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start.sec = 1

        msg.points.append(point)

        self.gripper_publisher.publish(msg)

    def move_gripper(self, positions, goal_handle, status):

        self.publish_gripper_target(positions)

        feedback = PickAndPlace.Feedback()
        feedback.status = status
        feedback.distance = 0

        for _ in range(50):

            if goal_handle.is_cancel_requested:
                return False

            goal_handle.publish_feedback(feedback)

            if all(
                name in self.current_positions
                for name in self.gripper_joint_names
            ):

                errors = [
                    abs(
                        self.current_positions[name] - target
                    )
                    for name, target in zip(
                        self.gripper_joint_names,
                        positions
                    )
                ]

                if max(errors) < 0.003:
                    return True

            time.sleep(0.1)

        raise TimeoutError(
            'Gripper did not reach the target within 5 seconds'
        )

    def calculate_distance(self, target_pose):

        if not all(
            name in self.current_positions
            for name in self.joint_names
        ):
            return -1

        q = [
            self.current_positions[name]
            for name in self.joint_names
        ]

        current_xyz = get_end_effector_position(*q)

        target_xyz = (
            target_pose.position.x,
            target_pose.position.y,
            target_pose.position.z
        )

        distance = math.sqrt(
            sum(
                (a - b) ** 2
                for a, b in zip(current_xyz, target_xyz)
            )
        )

        return int(distance * 1000)

    def move_to_pose(self, pose, goal_handle, status):

        x, y, z, phi = self.get_pose_angles(pose)

        joint_angles = inverse_kinematics(
            x, y, z, phi
        )

        self.publish_joint_target(joint_angles)

        feedback = PickAndPlace.Feedback()
        feedback.status = status

        for _ in range(100):

            if goal_handle.is_cancel_requested:
                return False

            if all(
                name in self.current_positions
                for name in self.joint_names
            ):

                errors = [
                    abs(
                        self.current_positions[name] - target
                    )
                    for name, target in zip(
                        self.joint_names,
                        joint_angles
                    )
                ]

                if max(errors) < 0.03:

                    feedback.distance = self.calculate_distance(pose)
                    goal_handle.publish_feedback(feedback)

                    return True

            feedback.distance = self.calculate_distance(pose)
            goal_handle.publish_feedback(feedback)

            time.sleep(0.1)

        raise TimeoutError(
            'Robot did not reach the target within 10 seconds'
        )

    def execute_callback(self, goal_handle):

        self.get_logger().info(
            'New Pick and Place goal received'
        )

        result = PickAndPlace.Result()

        try:

            # Status 0: Moving to pick
            success = self.move_to_pose(
                goal_handle.request.pick_pose,
                goal_handle,
                0
            )

            if not success:
                goal_handle.canceled()
                result.success = False
                return result

            # Status 1: Close gripper
            success = self.move_gripper(
                [-0.012, 0.012],
                goal_handle,
                1
            )

            if not success:
                goal_handle.canceled()
                result.success = False
                return result

            # Status 2: Moving to drop
            success = self.move_to_pose(
                goal_handle.request.drop_pose,
                goal_handle,
                2
            )

            if not success:
                goal_handle.canceled()
                result.success = False
                return result

            # Status 3: Open gripper
            success = self.move_gripper(
                [0.0, 0.0],
                goal_handle,
                3
            )

            if not success:
                goal_handle.canceled()
                result.success = False
                return result

            goal_handle.succeed()

            result.success = True

            self.get_logger().info(
                'Pick and Place sequence completed'
            )

            return result

        except (
            ValueError,
            ZeroDivisionError,
            TimeoutError
        ) as error:

            self.get_logger().error(
                f'Pick and Place failed: {error}'
            )

            goal_handle.abort()

            result.success = False

            return result


def main(args=None):

    rclpy.init(args=args)

    node = PickAndPlaceServer()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
