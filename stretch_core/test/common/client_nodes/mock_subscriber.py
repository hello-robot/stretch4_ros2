from threading import Event, Thread

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import rclpy
import rclpy.executors
import rclpy.node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage


class MockSubscriberNode(rclpy.node.Node):
    """
    A common test node to subscribe to topics and wait for them to be published.
    Useful for validating topic rates and latched logic.
    """
    def __init__(self, name='mock_subscriber_node'):
        super().__init__(name)
        self.events = {
            'battery': Event(),
            'mode': Event(),
            'joint_states': Event(),
            'is_homed': Event(),
            'is_runstopped': Event(),
            'odom': Event(),
            'tool': Event(),
            'tf': Event(),
            'diagnostics': Event()
        }
        self.msg_counts = {k: 0 for k in self.events.keys()}
        self.latest_msgs = {k: None for k in self.events.keys()}
        # Every (parent, child) frame pair seen on /tf; latest_msgs['tf'] only keeps the last message
        self.tf_pairs = set()

        latching_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(BatteryState, 'battery', lambda msg: self._cb('battery', msg), 10)
        self.create_subscription(String, 'mode', lambda msg: self._cb('mode', msg), latching_qos)
        self.create_subscription(JointState, '/joint_states', lambda msg: self._cb('joint_states', msg), 10)
        self.create_subscription(Bool, '/is_homed', lambda msg: self._cb('is_homed', msg), latching_qos)
        self.create_subscription(Bool, '/is_runstopped', lambda msg: self._cb('is_runstopped', msg), latching_qos)
        self.create_subscription(Odometry, '/wheel_odom', lambda msg: self._cb('odom', msg), 10)
        self.create_subscription(String, '/tool', lambda msg: self._cb('tool', msg), latching_qos)
        self.create_subscription(TFMessage, '/tf', self._tf_cb, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', lambda msg: self._cb('diagnostics', msg), 10)

        # Setup background spinning
        self._spin_thread_shutdown_flag = Event()
        self._spin_thread = Thread(
            target=self._spinner,
            args=(self, rclpy.executors.SingleThreadedExecutor(),),
            daemon=True,
        )
        self._spin_thread.start()

    def _spinner(self, node, executor):
        try:
            while not self._spin_thread_shutdown_flag.is_set():
                rclpy.spin_once(node, executor=executor, timeout_sec=0.1)
        except rclpy.executors.ExternalShutdownException:
            pass

    def _tf_cb(self, msg):
        self.tf_pairs.update((t.header.frame_id, t.child_frame_id) for t in msg.transforms)
        self._cb('tf', msg)

    def _cb(self, key, msg):
        self.events[key].set()
        self.msg_counts[key] += 1
        self.latest_msgs[key] = msg

    def wait_for_message(self, topic_key: str, timeout: float = 5.0, fresh: bool = True) -> bool:
        """
        Wait for a message on the given topic key.

        Args:
            topic_key: Key in ``self.events`` / ``self.latest_msgs``.
            timeout: Maximum seconds to wait.
            fresh: If True, clear any prior event and wait for a new message.
                If False, return immediately if a message has already arrived.

        Returns:
            True if a message was received within the timeout, False otherwise.
        """
        if not fresh and self.latest_msgs[topic_key] is not None:
            return True
        if fresh:
            self.events[topic_key].clear()
        return self.events[topic_key].wait(timeout=timeout)

    def stop(self):
        self._spin_thread_shutdown_flag.set()
        self._spin_thread.join()
        self.destroy_node()
