"""Launches the stretch_core node behind a sensor topic when nothing is publishing it yet."""
import atexit
import os
import signal
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

from rclpy.node import Node

from stretch_core.vision.vision_topics import VisionTopics

DISCOVERY_TIMEOUT_S = 3.0
"""How long a node that just started may take to see publishers that were already there."""
LAUNCH_TIMEOUT_S = 60.0
USB_RECONNECT_S = 5.0
"""A Luxonis camera drops off the USB bus for a few seconds after the process using it exits."""


@dataclass
class _Launch:
    process: subprocess.Popen
    arguments: list[str]
    log_path: Path

    def error(self) -> str:
        last_lines = self.log_path.read_text(errors="replace").strip().splitlines()[-5:]
        return f"exited with code {self.process.returncode}. The end of {self.log_path}:\n" + "\n".join(last_lines)


def launch_file_for(topic: str) -> str:
    """The stretch_core launch file whose node publishes a camera or lidar topic."""
    if topic.startswith(VisionTopics.CAMERAS_NAMESPACE.value + "/"):
        return "luxonis.launch.py"
    if topic.startswith(VisionTopics.GRIPPER_CAMERA_NAMESPACE.value + "/"):
        return "gripper_camera.launch.py"
    if topic in (VisionTopics.lidar_points("left"), VisionTopics.lidar_points("right")):
        return "dual_hesai.launch.py"
    raise ValueError(f"Nothing publishes {topic}, and it is not known which launch file does. Start its node yourself.")


def launch_arguments_for(launch_file: str, topics: set[str]) -> list[str]:
    """Arguments that make a launch file publish `topics`, and no expensive ones besides."""
    if launch_file == "luxonis.launch.py":
        center = VisionTopics.CAMERAS_NAMESPACE.value + "/center/"
        use_center = any(topic.startswith(center) for topic in topics)
        return [f"use_center:={str(use_center).lower()}"]
    if launch_file == "dual_hesai.launch.py":
        return ["lidar_pipeline:=none"]  # Only the raw points, without the laser scan for navigation.
    return []


class TopicLauncher:
    """Checks which topics are running, and launches the nodes for the ones that are not.

    It only ever stops nodes it launched itself, when `stop()` is called or the program exits.
    """

    def __init__(self, node: Node):
        self._node = node
        self._topics: set[str] = set()
        self._launches: dict[str, _Launch] = {}

    def is_topic_running(self, topic: str, timeout: float = DISCOVERY_TIMEOUT_S) -> bool:
        """Whether any node publishes `topic`. Waits up to `timeout` seconds to discover one.

        This looks for a publisher rather than a message, because the camera node only sends some of its
        topics while something subscribes to them.
        """
        return not self._wait_for_publishers([topic], timeout)

    def ensure_topics_running(self, topics: list[str], timeout: float = LAUNCH_TIMEOUT_S):
        """Launches whatever is needed for every topic to have a publisher, and waits for it.

        Raises RuntimeError if a node fails to start, or a topic still has no publisher after `timeout` seconds.
        """
        self._topics.update(topics)
        missing = self._wait_for_publishers(topics, DISCOVERY_TIMEOUT_S)
        if not missing:
            return

        for launch_file in sorted({launch_file_for(topic) for topic in missing}):
            arguments = launch_arguments_for(launch_file, self._topics)
            running = self._launches.get(launch_file)
            if running is not None and running.process.poll() is None:
                if running.arguments == arguments:
                    continue
                # Ours, but without the center camera. A camera's streams cannot be changed while it runs.
                self._node.get_logger().info(f"Restarting {launch_file} with {' '.join(arguments)}.")
                self._stop_launch(launch_file)
                time.sleep(USB_RECONNECT_S)
            self._launch(launch_file, arguments)

        missing = self._wait_for_publishers(topics, timeout)
        if missing:
            raise RuntimeError(f"No publisher for {', '.join(missing)} after {timeout:.0f} s.")

    def check(self):
        """Raises RuntimeError if a node launched by this object has died."""
        for launch_file, launch in self._launches.items():
            if launch.process.poll() is not None:
                raise RuntimeError(f"`ros2 launch stretch_core {launch_file}` {launch.error()}")

    def stop(self):
        for launch_file in list(self._launches):
            self._stop_launch(launch_file)
        atexit.unregister(self.stop)

    def _wait_for_publishers(self, topics: list[str], timeout: float) -> list[str]:
        """Returns the topics that still have no publisher after `timeout` seconds."""
        deadline = time.monotonic() + timeout
        while True:
            missing = [topic for topic in topics if self._node.count_publishers(topic) == 0]
            if not missing or time.monotonic() >= deadline:
                return missing
            self.check()
            time.sleep(0.1)

    def _launch(self, launch_file: str, arguments: list[str]):
        command = ["ros2", "launch", "stretch_core", launch_file, *arguments]
        fd, log_path = tempfile.mkstemp(prefix=f"{launch_file.split('.')[0]}_", suffix=".log")
        self._node.get_logger().info(f"Launching `{' '.join(command)}`. Its output is in {log_path}.")
        with os.fdopen(fd, "w") as log:
            # In its own process group, so that stopping it also stops the nodes it starts, and Ctrl+C here
            # does not reach it before this process is done reading its topics.
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        if not self._launches:
            atexit.register(self.stop)
        self._launches[launch_file] = _Launch(process, arguments, Path(log_path))

    def _stop_launch(self, launch_file: str):
        process = self._launches.pop(launch_file).process
        if process.poll() is not None:
            return
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
