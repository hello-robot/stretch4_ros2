#!/usr/bin/env python3
"""
Look up the 3D point behind a pixel of the head or gripper cameras.

The gripper camera has its own depth image, aligned with its right color camera. The head
cameras have none, so their depth comes from the two lidars: this projects the latest scans
onto the ray through the pixel. Doing that only when asked costs nothing in between, and does
not need stretch_core's rgbd_node, which publishes a second copy of the color images.

~/depth_map does the same over a grid of the image, to show where clicking works and how well.
~/point_to_pixel goes the other way, to show where a point is in an image.
"""

from functools import partial
import os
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
import yaml

from stretch4_body.subsystem.cameras.models.camera_calibration import DEFAULT_CALIBRATION_FOLDER_PATH
from stretch_core.vision.vision_topics import VisionFrames, VisionTopics
from stretch_grasp.srv import DepthMap, PixelToPoint, PointToPixel
from stretch_grasp_nodes.geometry import (
    pixels_to_rays,
    point_from_depth_image,
    points_to_pixels,
    surfaces_along_rays,
    transform_points,
    transform_to_matrix,
)

HEAD_CAMERAS = {'head_left': 'left', 'head_right': 'right', 'head_center': 'center'}
GRIPPER_CAMERA = 'gripper'
LIDARS = ('left', 'right')
COMPRESSED_DEPTH_HEADER_BYTES = 12
MAX_DEPTH_MAP_CELLS = 20000


class LookupFailed(Exception):
    """No point for the pixel; the message says why."""


class RGBDLookup(Node):
    """Serve ~/pixel_to_point, ~/depth_map and ~/point_to_pixel."""

    def __init__(self, **kwargs):
        super().__init__('rgbd_lookup', **kwargs)
        self.declare_parameter('odom_frame', 'wheel_odom')
        self.declare_parameter('max_data_age', 1.0)  # s
        self.declare_parameter('max_distance', 5.0)  # m
        # How far from the pixel's ray to look for lidar returns, widening until there are some.
        self.declare_parameter('search_radii_deg', [0.6, 1.2, 2.5])
        # How well the cameras and lidars are calibrated to each other, for the error estimate.
        self.declare_parameter('angular_error_deg', 0.5)
        self.declare_parameter('camera_extrinsics_file', os.path.join(
            DEFAULT_CALIBRATION_FOLDER_PATH, 'camera_extrinsics.yaml'))
        self.to_center_camera = self.load_camera_extrinsics()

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
        self.create_service(PointToPixel, '~/point_to_pixel', self.point_to_pixel,
                            callback_group=ReentrantCallbackGroup())
        # One at a time, so that slow maps cannot take every thread from the clicks.
        self.create_service(DepthMap, '~/depth_map', self.depth_map,
                            callback_group=MutuallyExclusiveCallbackGroup())

    def load_camera_extrinsics(self):
        """
        Load the poses of the left and right head cameras in the center one, where measured.

        The URDF has these too, but the center camera is calibrated to the lidar after the other
        two are placed, which moves it and not them. That left them 1.5 degrees off on one
        robot: 8 cm at 3 m.
        """
        path = self.get_parameter('camera_extrinsics_file').value
        poses = {}
        try:
            with open(path) as f:
                extrinsics = yaml.safe_load(f)
            for side in ('left', 'right'):
                matrix = np.array(extrinsics[f'{side}_to_center'], dtype=np.float64)
                if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
                    raise ValueError(f'{side}_to_center is not a 4x4 matrix')
                poses[f'head_{side}'] = matrix
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as e:
            self.get_logger().warning(f'Using the head camera poses in the URDF, not the measured ones: {e!r}')
            return {}
        return poses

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

    def lookup_matrix_at(self, target_frame, source_frame, stamp):
        """
        Like lookup_matrix, with target_frame where it was at `stamp`, if tf has that.

        source_frame is taken where it is now; both are related through the odometry frame.
        """
        when = Time.from_msg(stamp)
        max_age = self.get_parameter('max_data_age').value
        if when.nanoseconds and abs((self.get_clock().now() - when).nanoseconds) * 1e-9 <= max_age:
            try:
                transform = self.tf_buffer.lookup_transform_full(
                    target_frame, when, source_frame, Time(), self.get_parameter('odom_frame').value)
                return transform_to_matrix(transform.transform)
            except tf2_ros.TransformException:
                pass  # not there yet, or too old: where it is now is close
        return self.lookup_matrix(target_frame, source_frame)

    def pixel_to_point(self, request, response):
        try:
            info = self.camera_info(request.camera)
            u, v = request.u, request.v
            if not request.normalized:
                u, v = u / info.width, v / info.height
            if not (0 <= u <= 1 and 0 <= v <= 1):
                raise LookupFailed(f'Pixel ({u * info.width:.0f}, {v * info.height:.0f}) is outside the image')
            frame, points, distances, errors = self.locate(request.camera, info, np.array([[u, v]]))
            if not np.isfinite(distances[0]):
                raise LookupFailed('No depth at that point. Try another spot on the object')
            if distances[0] > self.get_parameter('max_distance').value:
                raise LookupFailed(f'That point is too far away ({distances[0]:.1f} m)')
            odom_frame = self.get_parameter('odom_frame').value
            x, y, z = transform_points(self.lookup_matrix(odom_frame, frame), points)[0]
        except LookupFailed as e:
            self.get_logger().warning(str(e))
            response.success, response.message = False, str(e)
            return response
        response.success = True
        response.distance, response.error = float(distances[0]), float(errors[0])
        response.point = PointStamped()
        response.point.header.frame_id = odom_frame
        response.point.header.stamp = self.get_clock().now().to_msg()
        response.point.point.x = float(x)
        response.point.point.y = float(y)
        response.point.point.z = float(z)
        self.get_logger().info(f'{request.camera} ({u:.3f}, {v:.3f}): {response.distance:.2f} m away, '
                               f'+-{response.error:.2f} m, at ({x:.2f}, {y:.2f}, {z:.2f}) in {odom_frame}')
        return response

    def depth_map(self, request, response):
        try:
            columns, rows = request.columns, request.rows
            if not 0 < columns * rows <= MAX_DEPTH_MAP_CELLS:
                raise LookupFailed(f'The map must have 1 to {MAX_DEPTH_MAP_CELLS} cells')
            v, u = np.mgrid[:rows, :columns]
            uv = np.stack([(u.ravel() + 0.5) / columns, (v.ravel() + 0.5) / rows], axis=1)
            _, _, distances, errors = self.locate(request.camera, self.camera_info(request.camera), uv)
        except LookupFailed as e:
            response.success, response.message = False, str(e)
            return response
        distances[distances > self.get_parameter('max_distance').value] = np.nan
        response.success = True
        # 2 cm is the least that is not "no depth". Errors are rounded up.
        response.distance = np.nan_to_num(np.clip(np.round(distances / 0.02), 1, 255)).astype(np.uint8).tobytes()
        response.error = np.nan_to_num(np.clip(np.ceil(errors * 100), 0, 255)).astype(np.uint8).tobytes()
        return response

    def point_to_pixel(self, request, response):
        try:
            info = self.camera_info(request.camera)
            frame, pose = self.camera_pose(request.camera, info)
            matrix = np.linalg.inv(pose) @ self.lookup_matrix_at(
                frame, request.point.header.frame_id, request.stamp)
            p = request.point.point
            try:
                u, v = points_to_pixels(transform_points(matrix, np.array([[p.x, p.y, p.z]])), info)[0]
            except ValueError as e:
                raise LookupFailed(str(e))
        except LookupFailed as e:
            response.success, response.message = False, str(e)
            return response
        response.success = True
        response.in_view = bool(0 <= u <= info.width and 0 <= v <= info.height)  # False for NaN
        if response.in_view:
            scale = (info.width, info.height) if request.normalized else (1, 1)
            response.u, response.v = float(u / scale[0]), float(v / scale[1])
        return response

    def camera_info(self, camera):
        if camera not in HEAD_CAMERAS and camera != GRIPPER_CAMERA:
            raise LookupFailed(f"Unknown camera '{camera}'")
        info = self.get_latest(f'{camera}_info')
        if info is None:
            raise LookupFailed(f'No camera info from {camera}: it is not running or not calibrated')
        if not info.width or not info.height or not info.k[0]:
            raise LookupFailed(f'{camera} is not calibrated')
        return info

    def locate(self, camera, info, uv):
        """
        Find what is at (N, 2) points of a camera's image, given as fractions of its size.

        Returns (frame, points in it, distances from the camera, errors), NaN where there is none.
        """
        try:
            rays = pixels_to_rays(uv * (info.width, info.height), info)
        except ValueError as e:
            raise LookupFailed(str(e))
        if camera == GRIPPER_CAMERA:
            points, errors = self.locate_in_depth_image(uv, rays)
            return info.header.frame_id, points, np.linalg.norm(points, axis=1), errors

        frame, pose = self.camera_pose(camera, info)
        cloud = transform_points(np.linalg.inv(pose), self.lidar_points(frame))
        distances, errors = surfaces_along_rays(
            cloud, rays, self.get_parameter('search_radii_deg').value,
            self.get_parameter('angular_error_deg').value)
        points = rays / np.linalg.norm(rays, axis=1, keepdims=True) * distances[:, None]
        return frame, transform_points(pose, points), distances, errors

    def camera_pose(self, camera, info):
        """The frame to place a camera in, and its pose in that frame."""
        if camera in self.to_center_camera:
            return VisionFrames.camera_frame('center'), self.to_center_camera[camera]
        return info.header.frame_id, np.eye(4)

    def lidar_points(self, frame):
        """Return the latest returns of both lidars in `frame`."""
        clouds = []
        for lidar in LIDARS:
            data = self.get_latest(f'lidar_{lidar}')
            if data is None:
                continue
            cloud = deserialize_message(data, PointCloud2)
            points = read_points(cloud, field_names=('x', 'y', 'z'))
            points = np.stack([points['x'], points['y'], points['z']], axis=-1).reshape(-1, 3)
            points = points[np.isfinite(points).all(axis=1)].astype(np.float64)
            # Where there was no return, the driver may put a point at the lidar itself.
            points = points[np.abs(points).max(axis=1) > 1e-3] if len(points) else points
            clouds.append(transform_points(self.lookup_matrix(frame, cloud.header.frame_id), points))
        if not clouds:
            raise LookupFailed('No lidar data, which the head cameras need for depth')
        return np.concatenate(clouds)

    def locate_in_depth_image(self, uv, rays):
        depth = self.gripper_depth()
        height, width = depth.shape[:2]
        points, errors = np.full((len(uv), 3), np.nan), np.full(len(uv), np.nan)
        for i, ((u, v), ray) in enumerate(zip(uv, rays)):
            point, error = point_from_depth_image(depth, u * width, v * height, ray)
            if point is not None:
                points[i], errors[i] = point, error
        return points, errors

    def gripper_depth(self):
        """Return the latest gripper depth image, in mm."""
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
        return depth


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
