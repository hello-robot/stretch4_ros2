#!/usr/bin/env python3
"""Node that finds the robot on the map from the current scan, on request.

Service:
  ~/localize  std_srvs/Trigger
      Publishes the pose on initialpose if it is accepted. The reply starts with LOCALIZED,
      NOT_ACCEPTED, FAILED or NO_DATA, followed by the details (fit=, lead=, ...).
Subscribes: map, scan.
"""
import math
from dataclasses import fields

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
import tf2_ros

from stretch_nav2.global_localization import GlobalLocalizer, LocalizerParams
from stretch_nav2.localization_scoring import DistanceField, scan_to_points, transform_points

# Only scans received this recently are used: the robot may have moved since an older one.
MAX_SCAN_AGE_S = 1.0
# Scans with fewer usable beams are rejected.
MIN_VALID_BEAMS = 20

# Returned when the pose is not accepted.
ADVICE = ('Not localizing. Move the robot to an area that has not changed much since the map '
          'was made (walls, doorways, fixed furniture in view) and call again, or set the pose '
          'manually (web app / RViz 2D Pose Estimate)')


class StaticGlobalLocalization(Node):
    def __init__(self):
        super().__init__('static_global_localization')
        p = self.declare_parameter
        self.global_frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.occupied_thresh = p('occupied_thresh', 65).value
        # Covariance sent with the pose: wide enough for AMCL to correct the last few centimetres.
        self.sigma_xy = p('initialpose_sigma_xy_m', 0.25).value
        self.sigma_yaw = p('initialpose_sigma_yaw_rad', 0.15).value
        # Search settings: one ROS parameter per LocalizerParams field, defaults from there.
        self.localizer_params = LocalizerParams(
            **{f.name: p(f.name, f.default).value for f in fields(LocalizerParams)})

        self.localizer = None
        self.latest_scan = None   # (receive time, LaserScan)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        scan_sub = self.create_subscription(LaserScan, 'scan', self.on_scan,
                                            qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_service(Trigger, '~/localize', self.on_localize)
        self.get_logger().info(
            f'Ready: call {self.get_fully_qualified_name()}/localize to find {self.base_frame} '
            f'on the map from {scan_sub.topic_name}')

    def on_map(self, msg):
        field = DistanceField.from_occupancy_grid(msg, self.occupied_thresh)
        self.localizer = GlobalLocalizer(field, self.localizer_params)
        self.get_logger().info(
            f'Map ready: {self.localizer.num_positions} candidate positions '
            f'every {self.localizer.xy_step_m:g} m')

    def on_scan(self, msg):
        self.latest_scan = (self.get_clock().now(), msg)

    def fail(self, response, why):
        response.success = False
        response.message = why
        self.get_logger().warn(f'localize: {why}')
        return response

    def on_localize(self, _request, response):
        if self.localizer is None:
            return self.fail(response, 'NO_DATA: no map received yet')
        if self.latest_scan is None:
            return self.fail(response, 'NO_DATA: no scan received yet')
        received, scan = self.latest_scan
        age = (self.get_clock().now() - received).nanoseconds * 1e-9
        if age > MAX_SCAN_AGE_S:
            return self.fail(response, f'NO_DATA: latest scan is {age:.1f} s old')
        try:
            # base <- laser is a static mount; the latest transform is fine.
            tf = self.tf_buffer.lookup_transform(self.base_frame, scan.header.frame_id, Time())
        except tf2_ros.TransformException as e:
            return self.fail(response, f'NO_DATA: no TF {self.base_frame} -> '
                                       f'{scan.header.frame_id}: {e}')

        pts = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max)
        t, q = tf.transform.translation, tf.transform.rotation
        pts_base = transform_points(pts, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

        result = self.localizer.localize(pts_base, min_beams=MIN_VALID_BEAMS)
        if result.best is None:
            return self.fail(response, f'FAILED: {result.reason}')

        b = result.best
        runner = f', runner-up {result.runner_up}' if result.runner_up else ''
        lead = f'{b.fit - result.runner_up.fit:.2f}' if result.runner_up else 'none'
        summary = (f'x={b.x:.3f} y={b.y:.3f} yaw={math.degrees(b.yaw):.1f}deg fit={b.fit:.2f} '
                   f'lead={lead} '
                   f'(inliers={b.inlier_ratio:.2f}, see-through={b.see_through:.2f}){runner}; '
                   f'{result.num_coarse_poses} coarse poses in {result.elapsed_s:.2f} s')
        if not result.accepted:
            return self.fail(response, f'NOT_ACCEPTED: {result.reason}. {ADVICE}. '
                                       f'Best: {summary}')

        self.pose_pub.publish(self.make_initialpose(b, scan.header.stamp))
        response.success = True
        response.message = f'LOCALIZED {summary}'
        self.get_logger().info(f'localize: {response.message}')
        return response

    def make_initialpose(self, cand, stamp):
        msg = PoseWithCovarianceStamped()
        # Stamped with the scan time: AMCL moves it forward with odometry to "now".
        msg.header.stamp = stamp
        msg.header.frame_id = self.global_frame
        msg.pose.pose.position.x = cand.x
        msg.pose.pose.position.y = cand.y
        msg.pose.pose.orientation.z = math.sin(cand.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(cand.yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.sigma_xy ** 2
        cov[35] = self.sigma_yaw ** 2
        msg.pose.covariance = cov
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = StaticGlobalLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError:
            pass  # rclpy's own SIGINT/SIGTERM handler already shut the context down


if __name__ == '__main__':
    main()
