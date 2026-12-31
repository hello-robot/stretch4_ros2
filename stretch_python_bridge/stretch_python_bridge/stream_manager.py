import threading
import types
import queue
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, CameraInfo, Imu
import ros2_numpy
import numpy as np
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

from .image_bridge import ImageFrame, compressed_image_message_to_frame
from .pointcloud_bridge import PointCloudFrame, LidarPointCloudFrame, StereoPointCloudFrame
from .transforms_bridge import TransformsFrame, transform_to_list, to_matrix
from .camera_info_bridge import CameraInfoFrame
from .imu_bridge import ImuFrame
from .topic_launcher import LAUNCH_TIMEOUT_S, TopicLauncher

SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
# An IMU sends many small messages, and unlike with images the ones in between matter.
IMU_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)

class StreamManager:
    def __init__(self):
        if not rclpy.ok():
            rclpy.init()
            
        self.node = rclpy.create_node('stream_manager_node')
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        
        # Unified queue for all arriving messages
        # We don't cap the size strictly at 1 here since multiple topics are feeding it,
        # but we do want to avoid stale backlog. We will drain it on fetch.
        self.master_queue = queue.Queue()
        
        # State tracking
        self.latest_frames = {}
        self.generator_to_topic = {}
        self.tf_streams = {} # key -> (target_frame, base_frame)
        self.tf_last_stamps = {}
        
        # TF Setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        
        self._launcher = TopicLauncher(self.node)

        self._running = True
        
        # Threads
        self.executor_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.executor_thread.start()
        
        self.tf_poll_thread = threading.Thread(target=self._tf_polling_loop, daemon=True)
        self.tf_poll_thread.start()

    def is_topic_running(self, topic_name: str) -> bool:
        """Whether any node is publishing `topic_name`."""
        return self._launcher.is_topic_running(topic_name)

    def ensure_topics_running(self, topic: str | None = None, timeout: float = LAUNCH_TIMEOUT_S):
        """Launches the stretch_core nodes for the camera and lidar topics that nothing publishes yet.

        Checks every topic this manager streams, or only `topic` if given. Waits until they have a publisher,
        and raises RuntimeError if that fails. Nodes launched here are stopped again by `close()`. Nodes that
        were already running are left alone.
        """
        if topic is not None:
            topics = [topic]
        else:
            # Transforms are tracked by frame name in latest_frames too, but they are not topics.
            topics = [name for name in self.latest_frames if name not in self.tf_streams]
        self._launcher.ensure_topics_running(topics, timeout)

    def check_launched_nodes(self):
        """Raises RuntimeError if a node that `ensure_topics_running()` launched has died."""
        self._launcher.check()

    def add_image_topic(self, topic_name: str):
        self.latest_frames[topic_name] = None
        self.node.create_subscription(
            Image,
            topic_name,
            lambda msg, topic=topic_name: self._handle_image(msg, topic),
            SENSOR_QOS
        )

    def add_compressed_image_topic(self, topic_name: str):
        """Subscribes to a CompressedImage topic. Frames arrive still encoded, so nothing is decoded here."""
        self.latest_frames[topic_name] = None
        self.node.create_subscription(
            CompressedImage,
            topic_name,
            lambda msg, topic=topic_name: self._handle_compressed_image(msg, topic),
            SENSOR_QOS
        )

    def add_pointcloud_topic(self, topic_name: str):
        self.latest_frames[topic_name] = None
        self.node.create_subscription(
            PointCloud2,
            topic_name,
            lambda msg, topic=topic_name: self._handle_pc(msg, topic),
            SENSOR_QOS
        )

    def add_camera_info_topic(self, topic_name: str):
        self.latest_frames[topic_name] = None
        self.node.create_subscription(
            CameraInfo,
            topic_name,
            lambda msg, topic=topic_name: self._handle_camera_info(msg, topic),
            SENSOR_QOS
        )

    def add_imu_topic(self, topic_name: str):
        self.latest_frames[topic_name] = None
        self.node.create_subscription(
            Imu,
            topic_name,
            lambda msg, topic=topic_name: self._handle_imu(msg, topic),
            IMU_QOS
        )

    def add_tf_stream(self, target_frame: str, base_frame: str = "base_link"):
        key = target_frame
        self.latest_frames[key] = None
        self.tf_streams[key] = (target_frame, base_frame)
        self.tf_last_stamps[key] = 0.0

    def _handle_image(self, msg, topic):
        try:
            np_image = ros2_numpy.numpify(msg).copy()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            frame = ImageFrame(image=np_image, timestamp=stamp)
            self.latest_frames[topic] = frame
            self.master_queue.put((topic, frame))
        except Exception as e:
            self.node.get_logger().error(f'Image Convert error: {e}')

    def _handle_compressed_image(self, msg, topic):
        try:
            frame = compressed_image_message_to_frame(msg)
            self.latest_frames[topic] = frame
            self.master_queue.put((topic, frame))
        except Exception as e:
            self.node.get_logger().error(f'Compressed image error: {e}')

    def _handle_pc(self, msg, topic):
        try:
            pc_array = ros2_numpy.numpify(msg)
            timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            frame = PointCloudFrame.from_pointcloud2(pc_array, timestamp)
            self.latest_frames[topic] = frame
            self.master_queue.put((topic, frame))
        except Exception as e:
            self.node.get_logger().error(f'PC Convert error: {e}')

    def _handle_camera_info(self, msg, topic):
        try:
            k_matrix = np.array(msg.k).reshape((3, 3))
            d_coeffs = np.array(msg.d)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            frame = CameraInfoFrame(
                camera_matrix=k_matrix,
                distortion_coefficients=d_coeffs,
                distortion_model=msg.distortion_model,
                timestamp=stamp
            )
            self.latest_frames[topic] = frame
            self.master_queue.put((topic, frame))
        except Exception as e:
            self.node.get_logger().error(f'CameraInfo Convert error: {e}')

    def _handle_imu(self, msg, topic):
        try:
            orientation = np.array([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
            angular_velocity = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
            linear_acceleration = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            frame = ImuFrame(
                orientation=orientation,
                angular_velocity=angular_velocity,
                linear_acceleration=linear_acceleration,
                timestamp=stamp
            )
            self.latest_frames[topic] = frame
            self.master_queue.put((topic, frame))
        except Exception as e:
            self.node.get_logger().error(f'Imu Convert error: {e}')

    def create_topic_generator(self, topic: str):
        gen = self._create_topic_generator_impl(topic)
        self.generator_to_topic[gen] = topic
        return gen

    def _create_topic_generator_impl(self, topic: str):
        while rclpy.ok() and self._running:
            yield self.latest_frames.get(topic)

    def get(self, stream, block: bool = True, timeout: float | None = 10.0):
        start_time = time.time()
        is_gen = isinstance(stream, types.GeneratorType)
        topic = self.generator_to_topic.get(stream) if is_gen else stream

        is_synced_pipeline = any('left' in k or 'right' in k for k in self.latest_frames)
        is_primary = topic is not None and ('left' in topic or 'right' in topic)
        if is_synced_pipeline and not is_primary:
            block = False
        
        def check_val():
            if is_gen:
                return next(stream)
            return self.latest_frames.get(stream)
            
        val = check_val()
        if val is not None:
            if topic is not None and topic in self.latest_frames:
                self.latest_frames[topic] = None
            return val
            
        if not block:
            return None
            
        while rclpy.ok() and self._running:
            time_left = None
            if timeout is not None:
                elapsed = time.time() - start_time
                time_left = timeout - elapsed
                if time_left <= 0:
                    return None
            
            try:
                fetch_timeout = min(0.1, time_left) if time_left is not None else 0.1
                q_topic, frame = self.master_queue.get(block=True, timeout=fetch_timeout)
                self.latest_frames[q_topic] = frame
                
                val = check_val()
                if val is not None:
                    if topic is not None and topic in self.latest_frames:
                        self.latest_frames[topic] = None
                    self._drain_queue()
                    return val
            except queue.Empty:
                pass
                
        return None

    def _drain_queue(self):
        while not self.master_queue.empty():
            try:
                topic, frame = self.master_queue.get_nowait()
                self.latest_frames[topic] = frame
            except queue.Empty:
                break

    def _tf_polling_loop(self):
        # We manually sleep to poll TF buffer at roughly 100Hz
        while rclpy.ok() and self._running:
            for key, (target, base) in self.tf_streams.items():
                try:
                    stamped_transform = self.tf_buffer.lookup_transform(
                        base, target, rclpy.time.Time(), rclpy.duration.Duration(seconds=0)
                    )
                    stamp = stamped_transform.header.stamp.sec + stamped_transform.header.stamp.nanosec * 1e-9
                    if stamp > self.tf_last_stamps[key]:
                        self.tf_last_stamps[key] = stamp
                        trans, rot = transform_to_list(stamped_transform)
                        pose_mat = to_matrix(trans, rot)
                        
                        frame = TransformsFrame(transform=pose_mat, timestamp=stamp)
                        self.latest_frames[key] = frame
                        self.master_queue.put((key, frame))
                except (LookupException, ConnectivityException, ExtrapolationException):
                    pass
            time.sleep(0.01)

    def messages(self, timeout: float | None = None):
        """Generator that yields (topic, frame) for every message on every stream, in the order they arrived.

        `stream()` skips to the latest frame of each topic, while this never skips any. Yields None when
        nothing arrives for `timeout` seconds. Use either this or `stream()`, since they take messages from
        the same queue.
        """
        while rclpy.ok() and self._running:
            try:
                yield self.master_queue.get(timeout=timeout)
            except queue.Empty:
                yield None

    def stream(self, block: bool = True, timeout: float | None = None):
        """
        Unified generator that yields a dictionary containing the latest frames for all registered streams.
        Keys are topic strings (or target_frame strings for TFs).
        Values are the corresponding Frame dataclass.
        
        If block is True, this will wait until AT LEAST ONE new frame arrives across the registered streams.
        """
        try:
            while rclpy.ok() and self._running:
                
                arrived_any = False
                
                # If we are blocking, we wait for at least one message to arrive in the queue
                if block:
                    try:
                        topic, frame = self.master_queue.get(block=True, timeout=timeout)
                        self.latest_frames[topic] = frame
                        arrived_any = True
                    except queue.Empty:
                        yield None
                        continue
                
                # Drain the rest of the queue to ensure we have the absolute latest for all topics
                while not self.master_queue.empty():
                    try:
                        topic, frame = self.master_queue.get_nowait()
                        self.latest_frames[topic] = frame
                        arrived_any = True
                    except queue.Empty:
                        break
                        
                if not block and not arrived_any:
                    yield None
                    continue
                    
                # Yield a shallow copy of the state dictionary so the user gets a stable snapshot
                yield self.latest_frames.copy()
                
        except GeneratorExit:
            pass

    def close(self):
        self._running = False
        self._launcher.stop()
        self.node.destroy_node()
        self.executor.shutdown()
        self.executor_thread.join()
        self.tf_poll_thread.join()
