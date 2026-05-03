#!/usr/bin/env python3
"""Gazebo pose reset helper for wheelchair training episodes."""

import math

import rclpy
from geometry_msgs.msg import Pose, Quaternion, Twist
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_srvs.srv import Empty


class EpisodeResetManager(Node):
    """Reset the running Gazebo wheelchair model to a configured pose."""

    def __init__(self):
        super().__init__('episode_reset_manager')

        self.declare_parameter('model_name', 'wheelchair')
        self.declare_parameter('reference_frame', 'world')
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_z', 0.45)
        self.declare_parameter('initial_roll_deg', 0.0)
        self.declare_parameter('initial_pitch_deg', 0.0)
        self.declare_parameter('initial_yaw_deg', 0.0)

        self._load_pose_params()

        self.set_entity_state_client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.reset_srv = self.create_service(Empty, '~/reset_episode_pose', self._handle_reset_episode_pose)
        self.add_on_set_parameters_callback(self._on_param_update)

    def _load_pose_params(self):
        self.model_name = str(self.get_parameter('model_name').value)
        self.reference_frame = str(self.get_parameter('reference_frame').value)
        self.initial_x = float(self.get_parameter('initial_x').value)
        self.initial_y = float(self.get_parameter('initial_y').value)
        self.initial_z = float(self.get_parameter('initial_z').value)
        self.initial_roll = math.radians(float(self.get_parameter('initial_roll_deg').value))
        self.initial_pitch = math.radians(float(self.get_parameter('initial_pitch_deg').value))
        self.initial_yaw = math.radians(float(self.get_parameter('initial_yaw_deg').value))

    def _on_param_update(self, _params):
        try:
            self._load_pose_params()
            return SetParametersResult(successful=True)
        except Exception as exc:
            return SetParametersResult(successful=False, reason=str(exc))

    @staticmethod
    def _quaternion_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = Quaternion()
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q

    def _build_entity_state(self) -> EntityState:
        pose = Pose()
        pose.position.x = self.initial_x
        pose.position.y = self.initial_y
        pose.position.z = self.initial_z
        pose.orientation = self._quaternion_from_euler(
            self.initial_roll,
            self.initial_pitch,
            self.initial_yaw,
        )

        twist = Twist()

        state = EntityState()
        state.name = self.model_name
        state.reference_frame = self.reference_frame
        state.pose = pose
        state.twist = twist
        return state

    def _handle_reset_episode_pose(self, _request, response):
        if not self.set_entity_state_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/gazebo/set_entity_state service unavailable')
            return response

        req = SetEntityState.Request()
        req.state = self._build_entity_state()
        future = self.set_entity_state_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        result = future.result()
        if result is None or not result.success:
            status = result.status_message if result is not None else 'no response'
            self.get_logger().error(f'Failed to reset Gazebo entity pose: {status}')
            return response

        self.get_logger().info(
            '已重置 Gazebo 模型姿态 '
            f'x={self.initial_x:.3f} y={self.initial_y:.3f} z={self.initial_z:.3f} '
            f'roll={math.degrees(self.initial_roll):.2f}deg '
            f'pitch={math.degrees(self.initial_pitch):.2f}deg '
            f'yaw={math.degrees(self.initial_yaw):.2f}deg'
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeResetManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
