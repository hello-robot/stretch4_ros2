import time

from common.client_nodes.mock_subscriber import MockSubscriberNode
from common.launch_descriptions import stretch_driver_ld
import pytest


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_odom_published() -> None:
    """Verify odom messages are published by stretch_driver."""
    node = MockSubscriberNode()
    try:
        assert node.wait_for_message('odom', timeout=5.0), 'Did not receive odom msg!'
    finally:
        node.stop()


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_homed_published() -> None:
    """Verify is_homed messages are published by stretch_driver."""
    node = MockSubscriberNode()
    try:
        assert node.wait_for_message('is_homed', timeout=5.0, fresh=False), 'Did not receive is_homed msg!'
    finally:
        node.stop()


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_mode_published() -> None:
    """Verify mode messages are published with default active mode."""
    node = MockSubscriberNode()
    try:
        assert node.wait_for_message('mode', timeout=5.0, fresh=False), 'Did not receive mode msg!'
        assert node.latest_msgs['mode'].data == 'active', 'Default mode not active'
    finally:
        node.stop()


@pytest.mark.launch(fixture=stretch_driver_ld)
def test_tf_published_conditional() -> None:
    """
    Verify the wheel odometry TF is not broadcast when broadcast_odom_tf is False (the default).
    """
    node = MockSubscriberNode()
    try:
        assert node.wait_for_message('odom', timeout=5.0, fresh=False), 'Did not receive /wheel_odom msg!'
        odom = node.latest_msgs['odom']
        odom_pair = (odom.header.frame_id, odom.child_frame_id)

        time.sleep(2.0)  # collect /tf
        assert node.msg_counts['tf'] > 0, 'Did not receive any /tf msg, so the check would be vacuous'
        assert odom_pair not in node.tf_pairs, \
            f'{odom_pair[0]} -> {odom_pair[1]} TF broadcast when broadcast_odom_tf is False'
    finally:
        node.stop()
