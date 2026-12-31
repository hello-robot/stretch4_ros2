#!/usr/bin/env python3

from dataclasses import dataclass
from enum import Enum
import rclpy
from rclpy.node import Node
from scipy.constants import g as STANDARD_GRAVITY
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CompressedImage, Image, CameraInfo, Imu
import ros2_numpy
import numpy as np
import cv2
import yaml
import os
import sys
from pathlib import Path
import functools
import threading
import time
import traceback
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

# Every camera is read through the Stretch Body Server, which owns the devices. So this node can run
# while other programs stream the same cameras with their own SensorClient.
from stretch4_body.subsystem.sensors import ImuHistory, SensorClient, SensorError, SyncedImageFrame
from stretch4_body.subsystem.sensors.payloads import OPTICAL_TO_GRIPPER
from stretch4_body.subsystem.sensors.sync import system_clock_offset

from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

from stretch_python_bridge import compressed_format_with_sequence

from stretch_core.vision.rectify import CameraRectifier
from stretch_core.vision.ros_messages import (
    COMPRESSED_DEPTH_FORMAT,
    compressed_depth_payload,
    create_timestamp,
)
from stretch_core.vision.stereo_rectify import StereoRectifier
from stretch_core.vision.vision_topics import (
    VisionTopics,
    VisionFrames,
)

class LuxonisCameraNode(Node):
    def __init__(self):
        super().__init__('luxonis_camera_node')
        
        # Declare parameters
        self.declare_parameter('use_left', True)
        self.declare_parameter('use_right', True)
        self.declare_parameter('use_center', True)
        self.declare_parameter('is_gripper', False)
        self.declare_parameter(
            'use_stereo',
            False,
            ParameterDescriptor(description=(
                "If true, publish the head cameras as a rectified, row-aligned stereo pair on "
                "/cameras_head/stereo/{left,right}/, only while something subscribes. Needs both "
                "head cameras enabled.")))
        self.declare_parameter(
            'stereo_pitch_deg',
            25.0,
            ParameterDescriptor(description=(
                "Pitch of the rectified head stereo pair, degrees (> 0 up).")))
        self.declare_parameter(
            'stereo_focal_px',
            400.0,
            ParameterDescriptor(description=(
                "Rectified head stereo focal length, pixels. 0 keeps OpenCV's.")))
        self.declare_parameter(
            'stereo_output_size',
            [1600, 1200],
            ParameterDescriptor(description=(
                "[width, height] of the rectified head stereo images. [0, 0] = raw size.")))
        self.declare_parameter(
            'stereo_max_rate',
            0.0,
            ParameterDescriptor(description=(
                "Max rate of the head stereo pair, Hz. 0 = every frame.")))
        self.declare_parameter('camera_namespace', 'camera')
        self.declare_parameter(
            'use_compressed',
            True,
            ParameterDescriptor(description=(
                "If true, republish the MJPEG the Stretch Body Server captures on the compressed "
                "topics as-is. This is the fast path: nothing decodes or re-encodes, and a frame costs a "
                "fraction of the bandwidth of raw BGR. The raw and rotated topics are only published "
                "while something is subscribed to them, either way, because serving them means decoding "
                "every frame. The gripper's depth map is the exception: it is published on "
                "compressedDepth *instead of* image_raw, which does not exist at all while this is true."
            )),
        )
        self.declare_parameter(
            'use_system_timestamp',
            True,
            ParameterDescriptor(description=(
                "If true, stamp messages with when the frame was captured on the system clock, so "
                "that consumers can compare these stamps against the rest of the system. If false, "
                "on the monotonic clock that the camera driver uses."
            )),
        )

        self.declare_parameter(
            'fps',
            0,
            ParameterDescriptor(description=(
                "Frame rate to open the left and right head cameras at, overriding the rate they "
                "are configured with in stretch4_body's CAMERA_CONFIGS. 0 keeps that rate. The two "
                "are synced on-device into one stereo pair, so they share a rate; the center camera "
                "is not in that sync group and always keeps its own. A camera is open with one "
                "configuration at a time, so this fails while another program streams it at another rate."
            )),
        )

        # Get parameters
        self.use_left = self.get_parameter('use_left').value
        self.use_right = self.get_parameter('use_right').value
        self.use_center = self.get_parameter('use_center').value
        self.is_gripper = self.get_parameter('is_gripper').value
        self.use_stereo = self.get_parameter('use_stereo').value
        self.camera_namespace = self.get_parameter('camera_namespace').value
        self.use_compressed = self.get_parameter('use_compressed').value
        self.use_system_timestamp = self.get_parameter('use_system_timestamp').value
        self.fps = self.get_parameter('fps').value
        self.stereo_pitch_deg = float(self.get_parameter('stereo_pitch_deg').value)
        self.stereo_focal_px = float(self.get_parameter('stereo_focal_px').value)
        size = [int(v) for v in self.get_parameter('stereo_output_size').value]
        self.stereo_output_size = tuple(size) if len(size) == 2 and min(size) > 0 else None
        self.stereo_max_rate = float(self.get_parameter('stereo_max_rate').value)
        self.stereo_next_t = None

        # Publishers and camera info caches
        self.publishers_topics = {}
        self.compressed_publishers = {}
        # Depth is not MJPEG, so it does not share the compressed publishers above. Only the gripper
        # node has one, and only when it is publishing compressed.
        self.compressed_depth_publisher = None
        self.rotated_publishers = {}
        self.rect_publishers = {}
        self.stereo_publishers = {}
        self.stereo_info_publishers = {}
        # Built on first use, like the per-camera rectifiers: a pair nobody subscribes to should not
        # pay for loading calibration and building remap tables.
        self.stereo_rectifier = None
        self.stereo_camera_info = {}
        self.stereo_tf_broadcaster = None
        self.info_publishers = {}
        self.camera_info = {}

        # Which RGBCameras member each published camera name maps to, and the rectifier built from
        # its calibration. Rectifiers are created on first use, since a camera nobody subscribes to
        # on image_rect should not pay for loading a calibration or building remap tables.
        self.camera_types = {}
        self.rectifiers = {}

        # Sensor data (images, camera info) is published Best Effort
        self.sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        if self.is_gripper:
            # Gripper camera topics as requested and verified:
            # left -> /cameras_gripper/left/...
            # right -> /cameras_gripper/right/...
            # depth (stereo) -> /cameras_gripper/stereo/...
            self.get_logger().info("Configuring node for Gripper Camera Mode")
            
            # Left camera
            self.publishers_topics['left'] = self.create_publisher(
                Image, VisionTopics.gripper_image_raw('left'), self.sensor_qos)
            if self.use_compressed:
                self.compressed_publishers['left'] = self.create_publisher(
                    CompressedImage, VisionTopics.gripper_compressed('left'), self.sensor_qos)
            self.rect_publishers['left'] = self.create_publisher(
                Image, VisionTopics.gripper_image_rect('left'), self.sensor_qos)
            self.info_publishers['left'] = self.create_publisher(
                CameraInfo, VisionTopics.gripper_camera_info('left'), self.sensor_qos)
            self.camera_types['left'] = RGBCameras.gripper_left
            self.camera_info['left'] = self.load_camera_info_from_enum(RGBCameras.gripper_left)

            # Right camera
            self.publishers_topics['right'] = self.create_publisher(
                Image, VisionTopics.gripper_image_raw('right'), self.sensor_qos)
            if self.use_compressed:
                self.compressed_publishers['right'] = self.create_publisher(
                    CompressedImage, VisionTopics.gripper_compressed('right'), self.sensor_qos)
            self.rect_publishers['right'] = self.create_publisher(
                Image, VisionTopics.gripper_image_rect('right'), self.sensor_qos)
            self.info_publishers['right'] = self.create_publisher(
                CameraInfo, VisionTopics.gripper_camera_info('right'), self.sensor_qos)
            self.camera_types['right'] = RGBCameras.gripper_right
            self.camera_info['right'] = self.load_camera_info_from_enum(RGBCameras.gripper_right)

            # Depth camera (named stereo). Depth goes out on exactly one topic: PNG on compressedDepth
            # when publishing compressed, raw 16UC1 otherwise. The color topics keep their raw
            # decode-on-demand fallback, but depth has nothing to gain from one, since
            # decode_compressed_depth() reconstructs the exact same 16-bit map on the consumer's side.
            #
            # Deliberately Best Effort, like every other topic here, even though image_transport
            # advertises its compressedDepth topics RELIABLE. A subscriber that asks for RELIABLE will
            # not match this publisher and will receive nothing, so consumers ported from a
            # depthai-ros depth topic have to ask for Best Effort.
            if self.use_compressed:
                self.compressed_depth_publisher = self.create_publisher(
                    CompressedImage, VisionTopics.gripper_compressed_depth('stereo'), self.sensor_qos)
            else:
                self.publishers_topics['stereo'] = self.create_publisher(
                    Image, VisionTopics.gripper_image_raw('stereo'), self.sensor_qos)
            self.info_publishers['stereo'] = self.create_publisher(
                CameraInfo, VisionTopics.gripper_camera_info('stereo'), self.sensor_qos)
            self.camera_info['stereo'] = self.camera_info['right'] # share right camera info for depth

            self.imu_publisher = self.create_publisher(
                Imu, VisionTopics.gripper_imu(), QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
                
        else:
            self.get_logger().info("Configuring node for Head Cameras Mode")
            # Head cameras
            head_cameras = {
                'left': (self.use_left, RGBCameras.head_left),
                'right': (self.use_right, RGBCameras.head_right),
                'center': (self.use_center, RGBCameras.head_center),
            }
            for camera_name, (is_enabled, camera_type) in head_cameras.items():
                if not is_enabled:
                    continue

                self.publishers_topics[camera_name] = self.create_publisher(
                    Image, VisionTopics.image_raw(camera_name), self.sensor_qos)
                if self.use_compressed:
                    self.compressed_publishers[camera_name] = self.create_publisher(
                        CompressedImage, VisionTopics.compressed(camera_name), self.sensor_qos)
                self.rotated_publishers[camera_name] = self.create_publisher(
                    Image, VisionTopics.rotated_image(camera_name), self.sensor_qos)
                self.rect_publishers[camera_name] = self.create_publisher(
                    Image, VisionTopics.image_rect(camera_name), self.sensor_qos)
                self.info_publishers[camera_name] = self.create_publisher(
                    CameraInfo, VisionTopics.camera_info(camera_name), self.sensor_qos)
                self.camera_types[camera_name] = camera_type
                self.camera_info[camera_name] = self.load_camera_info_from_enum(camera_type)

            if self.use_stereo and self.use_left and self.use_right:
                for side in ('left', 'right'):
                    self.stereo_publishers[side] = self.create_publisher(
                        Image, VisionTopics.stereo_image_rect(side), self.sensor_qos)
                    self.stereo_info_publishers[side] = self.create_publisher(
                        CameraInfo, VisionTopics.stereo_camera_info(side), self.sensor_qos)
                self.stereo_tf_broadcaster = StaticTransformBroadcaster(self)
            elif self.use_stereo:
                self.get_logger().info(
                    "Not publishing a stereo pair: it needs both the left and right head cameras.")

        # Every stream is created before any of them is read, so that the Stretch Body Server opens each
        # camera once with all of them, instead of reopening it for the ones read later.
        self.fatal_error = None
        self.running = True
        self.sensors = SensorClient()
        publish_loops = self.open_gripper_streams() if self.is_gripper else self.open_head_streams()
        self.publish_threads = [
            threading.Thread(target=self.publish_loop, args=(loop,), daemon=True) for loop in publish_loops
        ]
        for thread in self.publish_threads:
            thread.start()

        self.get_logger().info('Luxonis camera node initialized')

    def load_camera_info_from_enum(self, camera_type):
        """Load camera calibration from RGBCameras.load_calibration()"""
        try:
            calib = camera_type.load_calibration()
            if calib is None:
                return None
                
            info = CameraInfo()
            info.width = calib.width
            info.height = calib.height
            info.distortion_model = calib.distortion_model.name.lower()
            
            # distortion coefficients d
            info.d = calib.distortion_coefficients.flatten().tolist()
            
            # camera matrix k (3x3)
            info.k = calib.camera_matrix.flatten().tolist()
            
            # rectification matrix r (3x3, identity by default)
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            
            # projection matrix p (3x4)
            fx = calib.camera_matrix[0, 0]
            fy = calib.camera_matrix[1, 1]
            cx = calib.camera_matrix[0, 2]
            cy = calib.camera_matrix[1, 2]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            
            if info.distortion_model in ["fisheye", "equidistant_with_recompute_extrinsics"]:
                info.distortion_model = "equidistant"
            elif info.distortion_model == "wide_angle":
                info.distortion_model = "plumb_bob"

            return info
        except Exception as e:
            self.get_logger().error(f'Failed to load calibration for {camera_type.name} via RGBCameras enum: {e}')
            return None
        
    def publish_loop(self, loop):
        """Runs one stream's publishing loop on its own thread, and shuts the node down if it fails."""
        try:
            loop()
            if self.running and rclpy.ok(context=self.context):
                raise RuntimeError("The camera stream ended unexpectedly.")
        except Exception as e:
            if not self.running or not rclpy.ok(context=self.context):
                return  # Already shutting down, which is likely what broke the stream.
            self.fatal_error = e
            self.get_logger().fatal(
                f'Luxonis camera node failed, shutting down: {e}\n{traceback.format_exc()}')
            rclpy.try_shutdown(context=self.context)

    def get_rectifier(self, camera_name: str) -> CameraRectifier | None:
        """The rectifier for a camera, built the first time it is asked for.

        A camera whose rectifier cannot be built caches None, so a missing calibration costs one
        error rather than one per frame.
        """
        if camera_name in self.rectifiers:
            return self.rectifiers[camera_name]

        rectifier = None
        try:
            rectifier = CameraRectifier(self.camera_types[camera_name])
        except Exception as ex:
            self.get_logger().error(f"Cannot rectify frames for {camera_name}: {ex}")
        self.rectifiers[camera_name] = rectifier
        return rectifier

    def get_stereo_rectifier(self):
        """The head stereo rectifier, built the first time it is asked for.

        A failure caches False so a missing or unusable calibration costs one error rather than one
        per frame.
        """
        if self.stereo_rectifier is None:
            try:
                self.stereo_rectifier = StereoRectifier(
                    pitch_deg=self.stereo_pitch_deg, focal_px=self.stereo_focal_px,
                    output_size=self.stereo_output_size)
                self.stereo_camera_info = {
                    side: self.stereo_rectifier.camera_info(side) for side in ('left', 'right')
                }
                self.publish_stereo_tf(self.stereo_rectifier)
                self.get_logger().info(
                    f"Head stereo pair rectified with a {self.stereo_rectifier.baseline_m:.4f} m baseline: "
                    f"{self.stereo_rectifier.size[0]}x{self.stereo_rectifier.size[1]}, "
                    f"f={self.stereo_rectifier.P1[0, 0]:.1f} px, pitch {self.stereo_pitch_deg:+.1f} deg.")
            except Exception as ex:
                self.get_logger().error(f"Cannot publish a head stereo pair: {ex}")
                self.stereo_rectifier = False
        return self.stereo_rectifier or None

    def publish_stereo_tf(self, rectifier: StereoRectifier):
        """Publishes each rectified stereo frame relative to its physical camera's optical frame.

        A rectified frame shares its camera's origin and differs only by the rectification rotation,
        which comes from calibration, so it is published here rather than in the URDF.
        """
        transforms = []
        for side in ('left', 'right'):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = rectifier.PARENT_FRAME[side]
            t.child_frame_id = VisionFrames.stereo_camera_frame(side)
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = rectifier.rect_frame_quaternion(side)
            transforms.append(t)
        self.stereo_tf_broadcaster.sendTransform(transforms)

    def publish_head_stereo_pair(self, frame, decoded: dict):
        """Publishes the head cameras as a rectified, row-aligned stereo pair.

        Frames go in UNROTATED. All of the mounting roll lives in the rectification rotations, so
        applying the usual rotate_k here would double-correct it.
        """
        if not self.stereo_publishers:
            return
        if not any(p.get_subscription_count() > 0 for p in self.stereo_publishers.values()):
            return

        rectifier = self.get_stereo_rectifier()
        if rectifier is None:
            return

        sources = {'left': getattr(frame, 'left', None), 'right': getattr(frame, 'right', None)}
        if any(f is None or f.image is None for f in sources.values()):
            return
        if not self.stereo_rate_allows(sources['left'].timestamp):
            return

        # One stamp for both images, or the stereo sync downstream will never pair them.
        stamp = self.create_stamp(sources['left'].timestamp)

        for side, img_frame in sources.items():
            try:
                image = decoded.get(side)
                if image is None:
                    image = self.decode_if_needed(img_frame)
                if image is None:
                    return
                rectified = (rectifier.rectify_left(image) if side == 'left'
                             else rectifier.rectify_right(image))
                frame_id = VisionFrames.stereo_camera_frame(side)

                img_msg = ros2_numpy.msgify(Image, rectified, encoding='bgr8')
                img_msg.header.stamp = stamp
                img_msg.header.frame_id = frame_id
                self.stereo_publishers[side].publish(img_msg)

                info_msg = self.stereo_camera_info[side]
                info_msg.header.stamp = stamp
                info_msg.header.frame_id = frame_id
                self.stereo_info_publishers[side].publish(info_msg)
            except Exception as ex:
                self.get_logger().error(f"Failed to publish the {side} stereo image: {ex}")
                return

    def stereo_rate_allows(self, t: float) -> bool:
        """Throttles by capture time on a fixed schedule, so jitter doesn't drop extra frames."""
        if self.stereo_max_rate <= 0.0:
            return True
        if self.stereo_next_t is not None and t < self.stereo_next_t:
            return False
        period = 1.0 / self.stereo_max_rate
        self.stereo_next_t = t + period if self.stereo_next_t is None else max(self.stereo_next_t + period, t)
        return True

    def create_stamp(self, system_seconds: float):
        """A capture time from SensorClient, which is on the system clock, as a ROS Time on the clock asked for."""
        if not self.use_system_timestamp:
            system_seconds -= system_clock_offset()
        return create_timestamp(system_seconds)

    def decode_if_needed(self, img_frame):
        """The frame as raw BGR pixels, decoding the bitstream first if the camera handed us one.

        Deliberately does not use ImageFrame.uncompress(), which would mutate the frame we are about to
        republish compressed.
        """
        if not img_frame.is_compressed():
            return img_frame.image

        image = cv2.imdecode(img_frame.image, cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().error("Failed to decode a compressed frame; skipping its raw publish.")
        return image

    def publish_camera_frame(self, img_frame, camera_name: str, frame_id: str, rotate_k: int | None = None):
        """Publishes one camera frame plus its CameraInfo, returning the decoded image if one was needed.

        An already-encoded frame goes out on the compressed topic as-is, which costs nothing but a
        memcpy. The raw and rotated topics need decoded pixels, so they are only served while someone
        is subscribed - otherwise the whole point of capturing MJPEG would be lost to a decode per frame.
        """
        if img_frame is None or img_frame.image is None:
            return None

        stamp = self.create_stamp(img_frame.timestamp)

        compressed_publisher = self.compressed_publishers.get(camera_name)
        if img_frame.is_compressed() and compressed_publisher is not None:
            compressed_msg = CompressedImage()
            compressed_msg.header.stamp = stamp
            compressed_msg.header.frame_id = frame_id
            # ROS 2 has no header.seq, so the sensor's sequence number rides along in the format string.
            compressed_msg.format = compressed_format_with_sequence(
                img_frame.compression_format or "jpeg", img_frame.frame_number
            )
            compressed_msg.data = img_frame.image.tobytes()
            compressed_publisher.publish(compressed_msg)

        image = None
        raw_publisher = self.publishers_topics.get(camera_name)
        if raw_publisher is not None and raw_publisher.get_subscription_count() > 0:
            image = self.decode_if_needed(img_frame)
            if image is not None:
                img_msg = ros2_numpy.msgify(Image, image, encoding='bgr8')
                img_msg.header.stamp = stamp
                img_msg.header.frame_id = frame_id
                raw_publisher.publish(img_msg)

        rotated_publisher = self.rotated_publishers.get(camera_name)
        if rotate_k and rotated_publisher is not None and rotated_publisher.get_subscription_count() > 0:
            try:
                if image is None:
                    image = self.decode_if_needed(img_frame)
                if image is not None:
                    rotated_msg = ros2_numpy.msgify(Image, np.rot90(image, k=rotate_k), encoding='bgr8')
                    rotated_msg.header.stamp = stamp
                    rotated_msg.header.frame_id = frame_id
                    rotated_publisher.publish(rotated_msg)
            except Exception as ex:
                self.get_logger().error(f"Failed to rotate and publish image for {camera_name}: {ex}")

        rect_publisher = self.rect_publishers.get(camera_name)
        if rect_publisher is not None and rect_publisher.get_subscription_count() > 0:
            rectifier = self.get_rectifier(camera_name)
            if rectifier is not None:
                try:
                    if image is None:
                        image = self.decode_if_needed(img_frame)
                    if image is not None:
                        rect_msg = ros2_numpy.msgify(Image, rectifier.rectify(image), encoding='bgr8')
                        rect_msg.header.stamp = stamp
                        rect_msg.header.frame_id = frame_id
                        rect_publisher.publish(rect_msg)
                except Exception as ex:
                    self.get_logger().error(f"Failed to rectify and publish image for {camera_name}: {ex}")

        if camera_name not in self.camera_info or self.camera_info[camera_name] is None:
            raise RuntimeError(f"Camera calibration file for {camera_name} is missing or could not be loaded!")
        info_msg = self.camera_info[camera_name]
        info_msg.header.stamp = stamp
        info_msg.header.frame_id = frame_id
        self.info_publishers[camera_name].publish(info_msg)
        return image

    def publish_depth_frame(self, depth, timestamp: float, frame_number: int | None):
        """Publishes one gripper depth map plus its CameraInfo.

        16-bit depth is not MJPEG encodable, so the compressed topic carries a PNG instead, laid out
        the way image_transport's compressedDepth transport lays it out. PNG encoding is lossless but
        costs real CPU per frame, unlike the memcpy the color topics pay, so neither the compressed
        nor the raw topic is served unless something is subscribed to it.
        """
        frame_id = VisionFrames.gripper_camera_frame('stereo')
        stamp = self.create_stamp(timestamp)

        depth_publisher = self.publishers_topics.get('stereo')
        if depth_publisher is not None and depth_publisher.get_subscription_count() > 0:
            img_msg = ros2_numpy.msgify(Image, depth, encoding='16UC1')
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = frame_id
            depth_publisher.publish(img_msg)

        if self.compressed_depth_publisher is not None and self.compressed_depth_publisher.get_subscription_count() > 0:
            try:
                compressed_msg = CompressedImage()
                compressed_msg.header.stamp = stamp
                compressed_msg.header.frame_id = frame_id
                # ROS 2 has no header.seq, so the sensor's sequence number rides along in the format string.
                compressed_msg.format = compressed_format_with_sequence(COMPRESSED_DEPTH_FORMAT, frame_number)
                compressed_msg.data = compressed_depth_payload(depth)
                self.compressed_depth_publisher.publish(compressed_msg)
            except Exception as ex:
                self.get_logger().error(f"Failed to compress and publish a depth frame: {ex}")

        if 'stereo' not in self.camera_info or self.camera_info['stereo'] is None:
            raise RuntimeError("Camera calibration file for gripper stereo is missing or could not be loaded!")
        info_msg = self.camera_info['stereo']
        info_msg.header.stamp = stamp
        info_msg.header.frame_id = frame_id
        self.info_publishers['stereo'].publish(info_msg)

    def publish_imu(self, history: ImuHistory):
        """Publishes every reading of the gripper camera's IMU since the previous call."""
        # SensorClient turns the readings to the gripper's axes. They are published in the camera's optical
        # frame instead, so that the frame_id below says what their axes are.
        linear_acceleration = history.linear_acceleration @ OPTICAL_TO_GRIPPER
        angular_velocity = history.angular_velocity @ OPTICAL_TO_GRIPPER
        orientation = Rotation.from_quat(history.orientation) * Rotation.from_matrix(OPTICAL_TO_GRIPPER)
        # ROS expects gravity to be included (REP 145), and the IMU has already removed it.
        acceleration = linear_acceleration + orientation.inv().apply([0.0, 0.0, STANDARD_GRAVITY])
        frame_id = VisionFrames.gripper_camera_frame('right')
        for timestamp, quaternion, rates, accel in zip(
                history.timestamps, orientation.as_quat(), angular_velocity, acceleration):
            msg = Imu()
            msg.header.stamp = self.create_stamp(float(timestamp))
            msg.header.frame_id = frame_id
            msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = quaternion.tolist()
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = rates.tolist()
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel.tolist()
            self.imu_publisher.publish(msg)

    def publish_while_subscribed(self, open_stream, publishers, publish):
        """Reads a stream only while something subscribes to one of `publishers`, and passes each frame's data to
        `publish`. For data that costs something to move even when nobody uses it."""
        while self.running:
            if not any(publisher.get_subscription_count() > 0 for publisher in publishers):
                time.sleep(0.5)
                continue
            stream = open_stream()
            try:
                for frame in stream:
                    if not self.running or not any(p.get_subscription_count() > 0 for p in publishers):
                        break
                    publish(frame.data)
            finally:
                stream.close()  # The camera stays open for the other streams.

    def open_gripper_streams(self):
        """Opens the gripper camera's streams, and returns the loops that publish them."""
        # is_run_pipeline=False keeps frames exactly as the Stretch Body Server captured them: JPEG, not
        # rotated, no extra full-frame copy. Anything that needs raw pixels decodes on demand.
        options = dict(is_rotate=False, is_run_pipeline=False)
        left = self.sensors.camera_gripper_left_compressed(**options)
        right = self.sensors.camera_gripper_right_compressed(**options)
        self.get_logger().info(
            f"Streaming the gripper camera from the Stretch Body Server (compressed={self.use_compressed})...")

        depth_publisher = (self.compressed_depth_publisher if self.compressed_depth_publisher is not None
                           else self.publishers_topics['stereo'])
        publish_depth = functools.partial(
            self.publish_while_subscribed,
            # Not synced to the images, so that their rate does not depend on whether depth is subscribed to.
            lambda: self.sensors.camera_gripper_depth(sync=False),
            [depth_publisher, self.info_publishers['stereo']],
            lambda depth: self.publish_depth_frame(depth.image, depth.timestamp, depth.frame_number))
        return [functools.partial(self.publish_gripper_frames, left, right), publish_depth,
                self.publish_imu_while_subscribed]

    def publish_gripper_frames(self, left_stream, right_stream):
        for left, right in zip(left_stream, right_stream):
            if not self.running or not rclpy.ok():
                break
            self.publish_camera_frame(left.data, 'left', VisionFrames.gripper_camera_frame('left'))
            self.publish_camera_frame(right.data, 'right', VisionFrames.gripper_camera_frame('right'))

    def publish_imu_while_subscribed(self):
        """The IMU sends 100 readings a second, so it is only read while something subscribes to it."""
        try:
            self.publish_while_subscribed(
                lambda: self.sensors.imu_gripper(sync=False), [self.imu_publisher],
                lambda imu: self.publish_imu(imu.history))
        except SensorError as error:
            if not self.running:
                return
            # Not every gripper camera has an IMU, and the camera's images are still worth publishing.
            self.get_logger().error(f"Not publishing the gripper camera's IMU: {error}")
            while self.running:
                time.sleep(0.5)

    def open_head_streams(self):
        """Opens a stream for the enabled head cameras, and returns the loops that publish them."""
        # See open_gripper_streams() for why nothing runs the image pipeline here.
        options = dict(is_rotate=False, is_run_pipeline=False)
        configs = {}
        if self.fps > 0:
            self.get_logger().info(f"Opening the left and right head cameras at {self.fps} fps.")
            configs = {
                camera_type: camera_type.config_with(fps=self.fps)
                for camera_type in (RGBCameras.head_left, RGBCameras.head_right)
            }

        streams = []
        if self.use_left and self.use_right:
            streams.append(self.sensors.camera_left_right_compressed(configs=configs, **options))
        elif self.use_left:
            streams.append(self.sensors.camera_left_compressed(config=configs.get(RGBCameras.head_left), **options))
        elif self.use_right:
            streams.append(self.sensors.camera_right_compressed(config=configs.get(RGBCameras.head_right), **options))
        if self.use_center:
            # Not synced to left and right, so that the slower center camera does not hold them back.
            streams.append(self.sensors.camera_center_compressed(sync=False, **options))
        if not streams:
            raise RuntimeError("No head camera is enabled. Set use_left, use_right or use_center to true.")

        self.get_logger().info(
            f"Streaming the head cameras from the Stretch Body Server (compressed={self.use_compressed})...")
        return [functools.partial(self.publish_head_frames, stream) for stream in streams]

    def publish_head_frames(self, stream):
        for sensor_frame in stream:
            if not self.running or not rclpy.ok():
                break
            frame = sensor_frame.data
            if isinstance(frame, SyncedImageFrame):
                decoded = {side: self.publish_head_frame(getattr(frame, side), side) for side in ('left', 'right')}
                self.publish_head_stereo_pair(frame, decoded)
            else:
                self.publish_head_frame(frame, frame.camera.removeprefix('head_'))

    def publish_head_frame(self, img_frame, camera_name: str):
        return self.publish_camera_frame(
            img_frame,
            camera_name,
            VisionFrames.camera_frame(camera_name),
            rotate_k=VisionFrames.camera_frame_number_of_rotations(camera_name),
        )

    def destroy_node(self):
        self.running = False
        if hasattr(self, 'sensors'):
            self.sensors.stop()  # Ends the streams that the publishing threads wait on.
        for thread in getattr(self, 'publish_threads', []):
            thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LuxonisCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if node.fatal_error is not None:
        sys.exit(1)


if __name__ == '__main__':
    main()
