#!/usr/bin/env python3
"""Node that finds the robot on the map and checks the current pose against the laser scan.

Services:
  static_global_localization/localize  std_srvs/Trigger
      Searches the whole map for the current scan and publishes the pose on initialpose if it is
      accepted. The reply starts with LOCALIZED, NOT_ACCEPTED, FAILED or NO_DATA, followed by
      the details (fit=, lead=, ...).
  localization/check  std_srvs/Trigger
      Scores the current pose; success = localized. The same check runs after every initialpose,
      once AMCL has applied it.
Publishes (latched):
  localization/score         std_msgs/Float32
  localization/is_localized  std_msgs/Bool
  localization/status        diagnostic_msgs/DiagnosticArray  verdict, trigger and score details
Subscribes: map, scan, amcl_pose, initialpose.
"""
import math
from collections import deque
from dataclasses import fields

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
import tf2_ros

from stretch_nav2.global_localization import GlobalLocalizer, LocalizerParams
from stretch_nav2.localization_scoring import (DistanceField, level_points, pose_sigmas,
                                               scan_to_points, transform_points)

# Scans averaged per check: one scan can be unlucky (a person walking past).
CHECK_NUM_SCANS = 3
# Only scans received this recently are used: the robot may have moved since an older one.
MAX_SCAN_AGE_S = 1.0
# Scans with fewer usable beams are not used.
MIN_VALID_BEAMS = 20
# How long to wait for TF at the scan's stamp before falling back to the latest TF.
TF_TIMEOUT_S = 0.1

# Returned when the localize pose is not accepted.
ADVICE = ('Not localizing. Move the robot to an area that has not changed much since the map '
          'was made (walls, doorways, fixed furniture in view) and call again, or set the pose '
          'manually (web app / RViz 2D Pose Estimate)')


class LocalizationTools(Node):
    def __init__(self):
        super().__init__('localization_tools')

        p = self.declare_parameter
        self.global_frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.occupied_thresh = p('occupied_thresh', 65).value
        self.localizer_params = LocalizerParams(
            **{f.name: p(f.name, f.default).value for f in fields(LocalizerParams)})
        # Covariance sent with a localize pose: wide enough for AMCL to correct the last few cm.
        self.sigma_xy = p('initialpose_sigma_xy_m', 0.25).value
        self.sigma_yaw = p('initialpose_sigma_yaw_rad', 0.15).value
        self.good_score = p('good_score', 0.45).value
        self.bad_score = p('bad_score', 0.35).value
        self.amcl_wait_s = p('amcl_wait_s', 2.0).value
        self.amcl_tf_tolerance = Duration(seconds=p('amcl_transform_tolerance_s', 0.5).value)
        if self.bad_score > self.good_score:
            raise ValueError('bad_score must not exceed good_score')

        self.localizer = None
        self.amcl_sigmas = None  # (sigma_xy, sigma_yaw) from the latest amcl_pose
        self.recent_scans = deque(maxlen=CHECK_NUM_SCANS)  # (receive time, scan)
        # Check pending after an initialpose: when it arrived, the first scan stamp TF has AMCL's
        # new pose for (None until AMCL publishes it), and the scans collected since.
        self.pending_since = None
        self.first_valid_stamp = None
        self.pending_scans = []

        self.tf_buffer = tf2_ros.Buffer()
        # Own node and spin thread, so the blocking lookups in our callbacks can't starve it.
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, None, spin_thread=True)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        scan_sub = self.create_subscription(LaserScan, 'scan', self.on_scan,
                                            qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_initialpose, 10)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.score_pub = self.create_publisher(Float32, 'localization/score', latched)
        self.localized_pub = self.create_publisher(Bool, 'localization/is_localized', latched)
        self.status_pub = self.create_publisher(DiagnosticArray, 'localization/status', latched)
        self.create_service(Trigger, 'static_global_localization/localize', self.on_localize)
        self.create_service(Trigger, 'localization/check', self.on_check)

        self.localized_pub.publish(Bool(data=False))
        self.get_logger().info(f'Ready: matching {scan_sub.topic_name} against the map')

    # ---------------------------------------------------------------- inputs
    def on_map(self, msg):
        field = DistanceField.from_occupancy_grid(msg, self.occupied_thresh)
        self.localizer = GlobalLocalizer(field, self.localizer_params)
        self.get_logger().info(
            f'Map ready: {msg.info.width}x{msg.info.height} @ {msg.info.resolution} m, '
            f'{self.localizer.num_positions} candidate positions')
        if field.num_occupied == 0:
            self.get_logger().warn(
                f'Map has no cells >= occupied_thresh ({self.occupied_thresh}); '
                'every beam will be an outlier')

    def on_amcl_pose(self, msg):
        self.amcl_sigmas = pose_sigmas(msg.pose.covariance)
        if self.pending_since is not None and self.first_valid_stamp is None:
            self.first_valid_stamp = Time.from_msg(msg.header.stamp) + self.amcl_tf_tolerance

    def on_initialpose(self, _msg):
        # Restart the wait if poses come in quick succession: only the last one matters.
        self.pending_since = self.get_clock().now()
        self.first_valid_stamp = None
        self.pending_scans = []

    def on_scan(self, scan):
        now = self.get_clock().now()
        self.recent_scans.append((now, scan))
        if self.pending_since is not None:
            self.collect_pending(now, scan)

    def fresh_scans(self):
        now = self.get_clock().now()
        return [scan for t, scan in self.recent_scans
                if (now - t).nanoseconds * 1e-9 <= MAX_SCAN_AGE_S]

    # ---------------------------------------------------------------- localize
    def on_localize(self, _request, response):
        def fail(why):
            response.success = False
            response.message = why
            self.get_logger().warn(f'localize: {why}')
            return response

        if self.localizer is None:
            return fail('NO_DATA: no map received yet')
        scans = self.fresh_scans()
        if not scans:
            return fail(f'NO_DATA: no scan received in the last {MAX_SCAN_AGE_S:g} s')
        scan = scans[-1]
        try:
            # base <- laser is a static mount; the latest transform is fine.
            tf = self.tf_buffer.lookup_transform(self.base_frame, scan.header.frame_id, Time())
        except tf2_ros.TransformException as e:
            return fail(f'NO_DATA: no TF {self.base_frame} -> {scan.header.frame_id}: {e}')

        pts = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max)
        t, q = tf.transform.translation, tf.transform.rotation
        pts_base = transform_points(pts, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

        result = self.localizer.localize(pts_base, min_beams=MIN_VALID_BEAMS)
        if result.best is None:
            return fail(f'FAILED: {result.reason}')

        b = result.best
        runner = f', runner-up {result.runner_up}' if result.runner_up else ''
        lead = f'{b.fit - result.runner_up.fit:.2f}' if result.runner_up else 'none'
        summary = (f'x={b.x:.3f} y={b.y:.3f} yaw={math.degrees(b.yaw):.1f}deg fit={b.fit:.2f} '
                   f'lead={lead} '
                   f'(inliers={b.inlier_ratio:.2f}, see-through={b.see_through:.2f}){runner}; '
                   f'{result.num_coarse_poses} coarse poses in {result.elapsed_s:.2f} s')
        if not result.accepted:
            return fail(f'NOT_ACCEPTED: {result.reason}. {ADVICE}. Best: {summary}')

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

    # ---------------------------------------------------------------- check
    def collect_pending(self, now, scan):
        """After an initialpose: score the next few scans once AMCL has applied the pose."""
        if self.first_valid_stamp is None:
            waited = (now - self.pending_since).nanoseconds * 1e-9
            if waited < self.amcl_wait_s:
                return  # until AMCL publishes the new pose, TF still holds the old one
        elif Time.from_msg(scan.header.stamp) < self.first_valid_stamp:
            return  # TF at this scan's time is still AMCL's old pose
        self.pending_scans.append(scan)
        if len(self.pending_scans) < CHECK_NUM_SCANS:
            return
        scans = self.pending_scans
        self.pending_since, self.first_valid_stamp, self.pending_scans = None, None, []
        localized, message = self.check_scans(scans, 'initialpose')
        if localized is None:
            # Tell listeners the check ran anyway, so a UI waiting on it doesn't hang.
            self.publish_unscored(scan.header.stamp, message, 'initialpose')
        self.get_logger().info(f'check after initialpose: {message}')

    def on_check(self, _request, response):
        scans = self.fresh_scans()
        if not scans:
            response.success = False
            response.message = f'NO_DATA: no scan received in the last {MAX_SCAN_AGE_S:g} s'
            return response
        localized, response.message = self.check_scans(scans, 'service')
        response.success = bool(localized)
        self.get_logger().info(f'localization/check: {response.message}')
        return response

    def check_scans(self, scans, trigger):
        """Score scans as one check and publish it, tagged with `trigger`.

        Returns (localized, message), or (None, message) if no scan could be scored.
        """
        results, reason = [], None
        for scan in scans:
            result, why = self.evaluate(scan)
            if result is None:
                reason = why
            else:
                results.append(result)
        if not results:
            return None, f'NO_DATA: {reason}'

        n = len(results)
        score = sum(c.fit for c, _ in results) / n
        details = {
            'inliers': sum(c.inlier_ratio for c, _ in results) / n,
            'see_through': sum(c.see_through for c, _ in results) / n,
            'correction_m': sum(d for _, d in results) / n,
        }
        localized = score >= self.good_score
        state = 'LOCALIZED' if localized else 'NOT_LOCALIZED'
        message = (f'{state} score={score:.3f} '
                   + ' '.join(f'{k}={v:.3f}' for k, v in details.items())
                   + f' scans={n} (good_score {self.good_score:g})')
        self.publish_result(scans[-1].header.stamp, score, details, localized, trigger)
        return localized, message

    def evaluate(self, scan):
        """((Candidate, correction_m), None), or (None, the reason the scan couldn't be scored)."""
        if self.localizer is None:
            return None, 'waiting for the map'
        points = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                scan.range_min, scan.range_max)
        if len(points) < MIN_VALID_BEAMS:
            return None, f'only {len(points)} valid beams (< {MIN_VALID_BEAMS})'
        tf = self.lookup_scan_transform(scan)
        if tf is None:
            return None, f'no TF {self.global_frame} -> {scan.header.frame_id}'

        # Score the laser's pose: the see-through check follows each beam from the laser.
        t, q = tf.transform.translation, tf.transform.rotation
        rel, yaw = level_points(points, (q.x, q.y, q.z, q.w))
        best = self.localizer.score_pose(rel, (t.x, t.y, yaw))
        return (best, math.hypot(best.x - t.x, best.y - t.y)), None

    def lookup_scan_transform(self, scan):
        frame = scan.header.frame_id
        try:
            return self.tf_buffer.lookup_transform(
                self.global_frame, frame, Time.from_msg(scan.header.stamp),
                timeout=Duration(seconds=TF_TIMEOUT_S))
        except tf2_ros.TransformException:
            pass
        try:
            return self.tf_buffer.lookup_transform(self.global_frame, frame, Time())
        except tf2_ros.TransformException as e:
            self.get_logger().debug(f'No TF {self.global_frame} -> {frame}: {e}')
            return None

    def verdict(self, score):
        if score >= self.good_score:
            return 'good'
        if score < self.bad_score:
            return 'bad'
        return 'unsure'

    def publish_result(self, stamp, score, details, is_localized, trigger):
        self.score_pub.publish(Float32(data=float(score)))
        self.localized_pub.publish(Bool(data=is_localized))

        sigma_xy, sigma_yaw = self.amcl_sigmas or (math.nan, math.nan)
        state = 'LOCALIZED' if is_localized else 'NOT_LOCALIZED'
        values = {
            'state': state,
            'verdict': self.verdict(score),
            'trigger': trigger,
            'score': f'{score:.3f}',
            **{k: f'{v:.3f}' for k, v in details.items()},
            'amcl_sigma_xy_m': f'{sigma_xy:.3f}' if math.isfinite(sigma_xy) else 'unknown',
            'amcl_sigma_yaw_rad': f'{sigma_yaw:.3f}' if math.isfinite(sigma_yaw) else 'unknown',
        }
        level = DiagnosticStatus.OK if is_localized else DiagnosticStatus.WARN
        self.publish_status(stamp, level, state, values)

    def publish_unscored(self, stamp, reason, trigger):
        self.publish_status(stamp, DiagnosticStatus.STALE, 'NO_DATA', {
            'state': 'NO_DATA', 'verdict': 'unknown', 'trigger': trigger, 'reason': reason})

    def publish_status(self, stamp, level, message, values):
        status = DiagnosticStatus(
            level=level, name='localization', message=message,
            hardware_id=self.global_frame,
            values=[KeyValue(key=k, value=v) for k, v in values.items()])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = stamp
        self.status_pub.publish(msg)

    def destroy_node(self):
        listener = self.tf_listener
        listener.executor.shutdown()
        listener.dedicated_listener_thread.join(timeout=2.0)
        listener.node.destroy_node()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationTools()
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
