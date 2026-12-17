"""TopicLauncher decides what to launch. Nothing is really launched here: no robot or running nodes are needed."""
import subprocess
import sys
from types import SimpleNamespace

import pytest

from stretch_python_bridge import (
    StreamManager,
    stream_camera_left_compressed,
    stream_lidar_points_left,
    topic_launcher,
)
from stretch_python_bridge.topic_launcher import TopicLauncher, launch_file_for

LEFT = "/cameras_head/left/image_raw/compressed"
CENTER = "/cameras_head/center/image_raw/compressed"
GRIPPER = "/cameras_gripper/right/image_raw/compressed"
LIDAR = "/lidar_points_left"


class FakeNode:
    def __init__(self, published=()):
        self.published = set(published)

    def count_publishers(self, topic):
        return int(topic in self.published)

    def get_logger(self):
        return SimpleNamespace(info=lambda message: None)


@pytest.fixture
def launcher(monkeypatch):
    """A TopicLauncher whose launches are idle processes that publish the topics of their launch file at once."""
    monkeypatch.setattr(topic_launcher, "DISCOVERY_TIMEOUT_S", 0.0)
    monkeypatch.setattr(topic_launcher, "USB_RECONNECT_S", 0.0)
    node = FakeNode()
    launcher = TopicLauncher(node)
    launcher.commands = []
    launcher.child = "import time; time.sleep(60)"
    real_popen = subprocess.Popen

    def popen(command, **kwargs):
        launcher.commands.append(command[3:])
        for topic in (LEFT, CENTER, GRIPPER, LIDAR):
            if launch_file_for(topic) == command[3] and (topic != CENTER or "use_center:=true" in command):
                if "sleep" in launcher.child:
                    node.published.add(topic)
        return real_popen([sys.executable, "-c", launcher.child], **kwargs)

    monkeypatch.setattr(topic_launcher.subprocess, "Popen", popen)
    launcher.node = node
    yield launcher
    launcher.stop()


def test_running_topics_are_left_alone(launcher):
    launcher.node.published.add(LEFT)
    launcher.ensure_topics_running([LEFT])
    assert launcher.commands == []


def test_only_missing_nodes_are_launched(launcher):
    launcher.node.published.add(GRIPPER)
    launcher.ensure_topics_running([LEFT, GRIPPER, LIDAR])
    assert launcher.commands == [["dual_hesai.launch.py", "lidar_pipeline:=none"],
                                 ["luxonis.launch.py", "use_center:=false"]]


def test_center_camera_restarts_our_node_once(launcher):
    launcher.ensure_topics_running([LEFT])
    first = launcher._launches["luxonis.launch.py"].process
    launcher.ensure_topics_running([CENTER])
    launcher.ensure_topics_running([LEFT, CENTER])
    assert [command[1] for command in launcher.commands] == ["use_center:=false", "use_center:=true"]
    assert first.poll() is not None


def test_failed_launch_reports_its_output(launcher):
    launcher.child = "import sys; print('camera is on fire'); sys.exit(1)"
    with pytest.raises(RuntimeError, match="camera is on fire"):
        launcher.ensure_topics_running([LEFT], timeout=10.0)


def test_stop_ends_what_was_launched(launcher):
    launcher.ensure_topics_running([GRIPPER])
    process = launcher._launches["gripper_camera.launch.py"].process
    launcher.stop()
    assert process.poll() is not None


def test_stream_manager_checks_all_of_its_topics_unless_given_one():
    manager = StreamManager()
    checked = []
    manager._launcher.ensure_topics_running = lambda topics, timeout: checked.append(topics)
    stream_camera_left_compressed(stream_manager=manager)
    stream_lidar_points_left(stream_manager=manager)
    manager.add_tf_stream(target_frame="grasp_center_link")
    manager.ensure_topics_running()
    manager.ensure_topics_running(GRIPPER)
    manager.close()
    assert checked == [[LEFT, LIDAR], [GRIPPER]]


def test_unknown_topic():
    with pytest.raises(ValueError):
        launch_file_for("/odom")
