#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


class GpsMapOdomBridge(Node):
    def __init__(self):
        super().__init__('gps_map_odom_bridge')

        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('output_topic', '/gps/odometry')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('publish_hz', 10.0)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('position_convention', 'enu')
        self.declare_parameter('yaw_convention', 'enu')
        self.declare_parameter('swap_xy', False)
        self.declare_parameter('x_sign', 1.0)
        self.declare_parameter('y_sign', 1.0)
        self.declare_parameter('yaw_sign', 1.0)
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('covariance_xy', 0.20)
        self.declare_parameter('covariance_yaw', 0.35)
        self.declare_parameter('covariance_v', 0.50)
        self.declare_parameter('accept_no_fix', True)

        self.gps_topic = str(self.get_parameter('gps_topic').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.child_frame_id = str(self.get_parameter('child_frame_id').value)
        self.publish_hz = max(0.1, float(self.get_parameter('publish_hz').value))
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.position_convention = str(self.get_parameter('position_convention').value).lower()
        self.yaw_convention = str(self.get_parameter('yaw_convention').value).lower()
        self.swap_xy = bool(self.get_parameter('swap_xy').value)
        self.x_sign = float(self.get_parameter('x_sign').value)
        self.y_sign = float(self.get_parameter('y_sign').value)
        self.yaw_sign = float(self.get_parameter('yaw_sign').value)
        self.yaw_offset = math.radians(float(self.get_parameter('yaw_offset_deg').value))
        self.covariance_xy = float(self.get_parameter('covariance_xy').value)
        self.covariance_yaw = float(self.get_parameter('covariance_yaw').value)
        self.covariance_v = float(self.get_parameter('covariance_v').value)
        self.accept_no_fix = bool(self.get_parameter('accept_no_fix').value)
        self._warned_no_fix_once = False

        self.origin_lat = None
        self.origin_lon = None
        self.latest_x = 0.0
        self.latest_y = 0.0
        self.latest_yaw = 0.0
        self.has_fix = False

        self.pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.create_subscription(NavSatFix, self.gps_topic, self._gps_cb, 20)
        self.create_subscription(Imu, self.imu_topic, self._imu_cb, 20)
        self.create_timer(1.0 / self.publish_hz, self._tick)

        self.get_logger().info(
            f'gps_map_odom_bridge started gps={self.gps_topic} imu={self.imu_topic} '
            f'output={self.output_topic} frame={self.frame_id} '
            f'position_convention={self.position_convention} yaw_convention={self.yaw_convention}'
        )

    @staticmethod
    def _normalize_convention(raw: str) -> str:
        val = raw.strip().lower()
        return val if val in ('enu', 'ned') else 'enu'

    def _imu_cb(self, msg: Imu):
        if not self.use_imu_yaw:
            return
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        yaw_convention = self._normalize_convention(self.yaw_convention)
        # robot_localization expects ENU yaw in ROS frames.
        if yaw_convention == 'ned':
            yaw = (math.pi * 0.5) - yaw
        self.latest_yaw = math.atan2(math.sin(yaw), math.cos(yaw))

    def _gps_cb(self, msg: NavSatFix):
        if msg.status.status == NavSatStatus.STATUS_NO_FIX and not self.accept_no_fix:
            return
        if msg.status.status == NavSatStatus.STATUS_NO_FIX and self.accept_no_fix and not self._warned_no_fix_once:
            self._warned_no_fix_once = True
            self.get_logger().warn(
                'GPS status is NO_FIX, but accept_no_fix=true so finite lat/lon will still be used for EKF.'
            )
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return

        lat = float(msg.latitude)
        lon = float(msg.longitude)
        if self.origin_lat is None:
            self.origin_lat = lat
            self.origin_lon = lon
            self.get_logger().info(f'GPS datum locked at lat={lat:.9f}, lon={lon:.9f}')

        east, north = self._latlon_to_local_xy(lat, lon, self.origin_lat, self.origin_lon)
        pos_convention = self._normalize_convention(self.position_convention)
        if pos_convention == 'ned':
            # NED: x=north, y=east (z=down is irrelevant in 2D nav).
            x, y = north, east
        else:
            # ENU: x=east, y=north (ROS default for geographic local frames).
            x, y = east, north
        if self.swap_xy:
            x, y = y, x
        self.latest_x = self.x_sign * x
        self.latest_y = self.y_sign * y
        self.has_fix = True

    @staticmethod
    def _latlon_to_local_xy(lat, lon, lat0, lon0):
        # Local tangent-plane approximation, valid for this small simulation area.
        r_earth = 6378137.0
        d_lat = math.radians(lat - lat0)
        d_lon = math.radians(lon - lon0)
        lat_m = math.radians((lat + lat0) * 0.5)
        x = d_lon * r_earth * math.cos(lat_m)
        y = d_lat * r_earth
        return x, y

    @staticmethod
    def _quat_from_yaw(yaw):
        return Quaternion(
            x=0.0,
            y=0.0,
            z=math.sin(yaw * 0.5),
            w=math.cos(yaw * 0.5),
        )

    def _tick(self):
        if not self.has_fix:
            return

        yaw = self.yaw_sign * self.latest_yaw + self.yaw_offset
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame_id
        msg.pose.pose.position.x = float(self.latest_x)
        msg.pose.pose.position.y = float(self.latest_y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = self._quat_from_yaw(yaw)
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.angular.z = 0.0

        msg.pose.covariance[0] = self.covariance_xy
        msg.pose.covariance[7] = self.covariance_xy
        msg.pose.covariance[35] = self.covariance_yaw
        msg.twist.covariance[0] = self.covariance_v
        msg.twist.covariance[7] = self.covariance_v
        msg.twist.covariance[35] = self.covariance_v

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GpsMapOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
