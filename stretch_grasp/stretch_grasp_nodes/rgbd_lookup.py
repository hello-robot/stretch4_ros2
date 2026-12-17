#!/usr/bin/env python3
"""
Look up the 3D point behind a pixel of the head or gripper cameras.

The gripper camera has its own depth image, aligned with its right color camera. The head
cameras have none, so their depth comes from the two lidars: this projects the latest scans
onto the ray through the pixel. Doing that only when asked costs nothing in between, and does
not need stretch_core's rgbd_node, which publishes a second copy of the color images.
"""

from functools import partial
import threading

import cv2
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
import tf2_ros

from stretch_core.vision.vision_topics import VisionTopics
from stretch_grasp.srv import PixelToPoint
from stretch_grasp_nodes.geometry import (
    pixel_to_ray,
    point_along_ray,
    point_from_depth_image,
    transform_points,
    transform_to_matrix,
)

HEAD_CAMERAS = {'head_left': 'left', 'head_right': 'right', 'head_center': 'center'}
GRIPPER_CAMERA = 'gripper'
LIDARS = ('left', 'right')
COMPRESSED_DEPTH_HEADER_BYTES = 12


class LookupFailed(Exception):
    """No point for the pixel; the message says why."""


class RGBDLookup(Node):
    """Serve ~/pixel_to_point."""

    def __init__(self, **kwargs):
        super().__init__('rgbd_lookup', **kwargs)
        self.declare_parameter('odom_frame', 'wheel_odom')
        self.declare_parameter('max_data_age', 1.0)  # s
        self.declare_parameter('max_distance', 5.0)  # m
        # How far from the pixel's ray to look for lidar returns, widening until there are some.
        self.declare_parameter('search_radii_deg', [0.6, 1.2, 2.5])

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Latest message of each stream, with the time it arrived. Clouds and depth images are
        # kept serialized: they are big, and only deserialized when someone asks for a point.
        self.latest = {}
        self.latest_lock = threading.Lock()
        sensor_group = MutuallyExclusiveCallbackGroup()

        def subscribe(key, message_type, topic, raw):
            self.create_subscription(message_type, topic, partial(self.store, key),
                                     qos_profile_sensor_data, raw=raw, callback_group=sensor_group)

        for lidar in LIDARS:
            subscribe(f'lidar_{lidar}', PointCloud2, VisionTopics.lidar_points(lidar), True)
        for name, camera in HEAD_CAMERAS.items():
            subscribe(f'{name}_info', CameraInfo, VisionTopics.camera_info(camera), False)
        subscribe('gripper_info', CameraInfo, VisionTopics.gripper_camera_info('right'), False)
        # The camera node publishes one of these two, depending on its use_compressed parameter.
        subscribe('gripper_depth_png', CompressedImage,
                  VisionTopics.gripper_compressed_depth('stereo'), True)
        subscribe('gripper_depth_raw', Image, VisionTopics.gripper_image_raw('stereo'), True)

        self.create_service(PixelToPoint, '~/pixel_to_point', self.pixel_to_point,
                            callback_group=ReentrantCallbackGroup())

    def store(self, key, message):
        with self.latest_lock:
            self.latest[key] = (self.get_clock().now(), message)

    def get_latest(self, key):
        """Return the newest message of a stream, or None if it has stopped or never started."""
        with self.latest_lock:
            stamp, message = self.latest.get(key, (None, None))
        max_age = Duration(seconds=self.get_parameter('max_data_age').value)
        if stamp is None or self.get_clock().now() - stamp > max_age:
            return None
        return message

    def lookup_matrix(self, target_frame, source_frame):
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame, source_frame, Time(), timeout=Duration(seconds=0.5))
        except tf2_ros.TransformException as e:
            raise LookupFailed(f'No transform from {source_frame} to {target_frame}: {e}')
        return transform_to_matrix(transform.transform)

    def pixel_to_point(self, request, response):
        try:
            frame, point = self.locate(request)
            distance = float(np.linalg.norm(point))
            if distance > self.get_parameter('max_distance').value:
                raise LookupFailed(f'That point is too far away ({distance:.1f} m)')
            odom_frame = self.get_parameter('odom_frame').value
            x, y, z = transform_points(self.lookup_matrix(odom_frame, frame), point[None])[0]
        except LookupFailed as e:
            self.get_logger().warning(str(e))
            response.success, response.message = False, str(e)
            return response
        response.success = True
        response.distance = distance
        response.point = PointStamped()
        response.point.header.frame_id = odom_frame
        response.point.header.stamp = self.get_clock().now().to_msg()
        response.point.point.x = float(x)
        response.point.point.y = float(y)
        response.point.point.z = float(z)
        return response

    def locate(self, request):
        """Return (camera frame, point in it)."""
        if request.camera not in HEAD_CAMERAS and request.camera != GRIPPER_CAMERA:
            raise LookupFailed(f"Unknown camera '{request.camera}'")
        info = self.get_latest(f'{request.camera}_info')
        if info is None:
            raise LookupFailed(f'No camera info from {request.camera}: it is not running or not calibrated')
        if not info.width or not info.height or not info.k[0]:
            raise LookupFailed(f'{request.camera} is not calibrated')

        u, v = request.u, request.v
        if request.normalized:
            u, v = u * info.width, v * info.height
        if not (0 <= u <= info.width and 0 <= v <= info.height):
            raise LookupFailed(f'Pixel ({u:.0f}, {v:.0f}) is outside the image')
        try:
            ray = pixel_to_ray(u, v, info)
        except ValueError as e:
            raise LookupFailed(str(e))

        if request.camera == GRIPPER_CAMERA:
            point = self.locate_in_depth_image(u / info.width, v / info.height, ray)
        else:
            point = self.locate_in_lidar(ray, info.header.frame_id)
        if point is None:
            raise LookupFailed('No depth at that point. Try another spot on the object')
        return info.header.frame_id, point

    def locate_in_lidar(self, ray, camera_frame):
        clouds = []
        for lidar in LIDARS:
            data = self.get_latest(f'lidar_{lidar}')
            if data is None:
                continue
            cloud = deserialize_message(data, PointCloud2)
            points = read_points(cloud, field_names=('x', 'y', 'z'))
            points = np.stack([points['x'], points['y'], points['z']], axis=-1).reshape(-1, 3)
            points = points[np.isfinite(points).all(axis=1)].astype(np.float64)
            clouds.append(transform_points(
                self.lookup_matrix(camera_frame, cloud.header.frame_id), points))
        if not clouds:
            raise LookupFailed('No lidar data, which the head cameras need for depth')
        return point_along_ray(np.concatenate(clouds), ray,
                               self.get_parameter('search_radii_deg').value)

    def locate_in_depth_image(self, u, v, ray):
        png, raw = self.get_latest('gripper_depth_png'), self.get_latest('gripper_depth_raw')
        depth = None
        if png is not None:
            data = np.frombuffer(deserialize_message(png, CompressedImage).data, dtype=np.uint8)
            data = data[COMPRESSED_DEPTH_HEADER_BYTES:]
            depth = cv2.imdecode(data, cv2.IMREAD_UNCHANGED) if data.size else None
        elif raw is not None:
            image = deserialize_message(raw, Image)
            if image.encoding in ('16UC1', 'mono16'):
                depth = np.frombuffer(image.data, dtype=np.uint16).reshape(image.height, -1)
        else:
            raise LookupFailed('No depth images from the gripper camera')
        if depth is None or depth.dtype != np.uint16:
            raise LookupFailed('Could not decode the gripper depth image')
        height, width = depth.shape[:2]
        return point_from_depth_image(depth, u * width, v * height, ray)


def main():
    rclpy.init()
    node = RGBDLookup()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
