#!/usr/bin/env python3
"""Node that checks whether the current pose matches the laser scan.

Checks after every initialpose, once AMCL has applied it, and on request.

Service:
  localization/check  std_srvs/Trigger  success = localized
Publishes (latched):
  localization/score         std_msgs/Float32
  localization/is_localized  std_msgs/Bool
  localization/status        diagnostic_msgs/DiagnosticArray  verdict, trigger and score details
Subscribes: map, scan, amcl_pose, initialpose.
"""
import math
from collections import deque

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
                                               scan_to_points)

# Scans averaged per check: one scan can be unlucky (a person walking past).
CHECK_NUM_SCANS = 3
# A service check only uses scans received this recently.
MAX_SCAN_AGE_S = 1.0
# Scans with fewer usable beams are not scored.
MIN_VALID_BEAMS = 20
# How long to wait for TF at the scan's stamp before falling back to the latest TF.
TF_TIMEOUT_S = 0.1


class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__('localization_monitor')

        p = self.declare_parameter
        self.global_frame = p('global_frame', 'map').value
        self.occupied_thresh = p('occupied_thresh', 65).value
        # Scoring settings shared with global localization (the other fields are search settings).
        defaults = LocalizerParams()
        self.scoring_params = LocalizerParams(**{
            name: p(name, getattr(defaults, name)).value
            for name in ('inlier_dist_m', 'wall_band_m', 'min_wall_blob_cells')})
        self.good_score = p('good_score', 0.45).value
        self.bad_score = p('bad_score', 0.35).value
        self.amcl_wait_s = p('amcl_wait_s', 2.0).value
        self.amcl_tf_tolerance = Duration(seconds=p('amcl_transform_tolerance_s', 0.5).value)
        if self.bad_score > self.good_score:
            raise ValueError('bad_score must not exceed good_score')

        self.scorer = None
        self.amcl_sigmas = None  # (sigma_xy, sigma_yaw) from the latest amcl_pose
        self.recent_scans = deque(maxlen=CHECK_NUM_SCANS)  # (receive time, scan)
        # Check pending after an initialpose: when it arrived, the first scan stamp TF has AMCL's
        # new pose for (None until AMCL publishes it), and the scans collected since.
        self.pending_since = None
        self.first_valid_stamp = None
        self.pending_scans = []

        self.tf_buffer = tf2_ros.Buffer()
        # The listener gets its own internal node and spin thread, so the blocking lookup with
        # timeout in our callbacks can't starve it. (Passing `self` with spin_thread=True would put
        # this node in two executors and run its callbacks concurrently.)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, None, spin_thread=True)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        scan_sub = self.create_subscription(LaserScan, 'scan', self.on_scan,
                                            qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_initialpose, 10)

        # Latched so late subscribers (e.g. a UI opened later) get the last result right away.
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.score_pub = self.create_publisher(Float32, 'localization/score', latched)
        self.localized_pub = self.create_publisher(Bool, 'localization/is_localized', latched)
        self.status_pub = self.create_publisher(DiagnosticArray, 'localization/status', latched)
        self.create_service(Trigger, 'localization/check', self.on_check)

        self.localized_pub.publish(Bool(data=False))
        self.get_logger().info(
            f'Ready: checks {scan_sub.topic_name} against the map in frame {self.global_frame} '
            'after each initial pose and on localization/check')

    def on_map(self, msg):
        field = DistanceField.from_occupancy_grid(msg, self.occupied_thresh)
        self.scorer = GlobalLocalizer(field, self.scoring_params)
        self.get_logger().info(
            f'Distance field built: {msg.info.width}x{msg.info.height} @ {msg.info.resolution} m, '
            f'{field.num_occupied} occupied cells')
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
        self.recent_scans.append((now, scan))  # just a reference; scored only by a check
        if self.pending_since is not None:
            self.collect_pending(now, scan)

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
        now = self.get_clock().now()
        fresh = [scan for t, scan in self.recent_scans
                 if (now - t).nanoseconds * 1e-9 <= MAX_SCAN_AGE_S]
        if not fresh:
            response.success = False
            response.message = f'NO_DATA: no scan received in the last {MAX_SCAN_AGE_S:g} s'
            return response
        localized, response.message = self.check_scans(fresh, 'service')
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

    def verdict(self, score):
        if score >= self.good_score:
            return 'good'
        if score < self.bad_score:
            return 'bad'
        return 'unsure'

    def evaluate(self, scan):
        """((Candidate, correction_m), None), or (None, the reason the scan couldn't be scored)."""
        if self.scorer is None:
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
        best = self.scorer.score_pose(rel, (t.x, t.y, yaw))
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
            level=level, name='localization_monitor', message=message,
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
    node = LocalizationMonitor()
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
