#!/usr/bin/env python3
"""
A window that shows a camera; click an object in it to move to a pre-grasp pose.

Keys: 1 to 4 pick the camera, space stops the robot, q quits.
"""

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from stretch_core.vision.vision_topics import VisionFrames, VisionTopics
from stretch_grasp.action import MoveToPregrasp
from stretch_grasp.srv import PixelToPoint
from stretch_grasp_nodes.geometry import unrotate_pixel

WINDOW = 'Click an object (1-4: camera, space: stop, q: quit)'
MAX_HEIGHT = 900
# Camera name, its image topic, and the quarter turns that make it upright.
CAMERAS = [
    *((f'head_{side}', VisionTopics.compressed(side),
       VisionFrames.camera_frame_number_of_rotations(side)) for side in ('right', 'left', 'center')),
    ('gripper', VisionTopics.gripper_compressed('right'), 0),
]


class ClickUI(Node):

    def __init__(self):
        super().__init__('stretch_grasp_click_ui')
        self.lookup = self.create_client(PixelToPoint, '/rgbd_lookup/pixel_to_point')
        self.pregrasp = ActionClient(self, MoveToPregrasp, '/stretch_grasp/move_to_pregrasp')
        self.image_sub = None
        self.goal_handle = None
        self.status = ''
        self.show_camera(0)
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW, self.on_mouse)

    def show_camera(self, index):
        self.camera, topic, self.quarter_turns = CAMERAS[index]
        self.image = None
        self.marker = None
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
        self.image_sub = self.create_subscription(
            CompressedImage, topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, message):
        image = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        self.image_size = (image.shape[1], image.shape[0])
        self.image = np.rot90(image, self.quarter_turns)

    def draw(self):
        if self.image is None:
            view = np.zeros((480, 640, 3), dtype=np.uint8)
            self.scale = 1.0
        else:
            self.scale = min(MAX_HEIGHT / self.image.shape[0], 1.0)
            view = cv2.resize(self.image, None, fx=self.scale, fy=self.scale,
                              interpolation=cv2.INTER_AREA)
        if self.marker is not None:
            cv2.drawMarker(view, self.marker, (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
        text = f'{self.camera}: {self.status or ("click an object" if self.image is not None else "no image")}'
        cv2.putText(view, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(view, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow(WINDOW, view)

    def on_mouse(self, event, x, y, *_):
        if event != cv2.EVENT_LBUTTONDOWN or self.image is None:
            return
        if not self.lookup.service_is_ready() or not self.pregrasp.server_is_ready():
            self.status = 'the stretch_grasp nodes are not running'
            return
        self.marker = (x, y)
        u, v = unrotate_pixel(x / self.scale, y / self.scale, *self.image_size, self.quarter_turns)
        request = PixelToPoint.Request(
            camera=self.camera, normalized=True,
            u=min(max(u / self.image_size[0], 0.0), 1.0), v=min(max(v / self.image_size[1], 0.0), 1.0))
        self.status = 'looking up depth'
        self.lookup.call_async(request).add_done_callback(self.on_point)

    def on_point(self, future):
        response = future.result()
        if not response.success:
            self.status = response.message
            return
        goal = MoveToPregrasp.Goal(target=response.point)
        self.pregrasp.send_goal_async(
            goal, feedback_callback=lambda m: setattr(self, 'status', m.feedback.stage),
        ).add_done_callback(self.on_goal_sent)

    def on_goal_sent(self, future):
        handle = future.result()
        if not handle.accepted:
            self.status = 'the robot is already moving to an object'
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        self.status = future.result().result.message
        self.goal_handle = None

    def stop(self):
        if self.goal_handle is not None:
            self.status = 'stopping'
            self.goal_handle.cancel_goal_async()

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.03)
            self.draw()
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return
            if key == ord(' '):
                self.stop()
            elif ord('1') <= key < ord('1') + len(CAMERAS):
                self.show_camera(key - ord('1'))


def main():
    rclpy.init()
    node = ClickUI()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        # Closing the window should not leave the robot moving with no way to stop it.
        if rclpy.ok() and node.goal_handle is not None:
            rclpy.spin_until_future_complete(node, node.goal_handle.cancel_goal_async(), timeout_sec=2.0)
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
