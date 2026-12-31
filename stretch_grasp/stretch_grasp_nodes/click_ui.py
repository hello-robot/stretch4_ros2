#!/usr/bin/env python3
"""
A window that shows a camera; click an object in it to move to a pre-grasp pose.

The image is tinted by distance where a click works, and dark where there is no depth or it is
inaccurate. Clicking an inaccurate spot only says so; click it again to go there anyway.
The cross-hair stays on what was clicked while the robot moves, in any of the cameras.

Keys: 1 to 4 pick the camera, d turns the tint on and off, space stops the robot, q quits.
"""

import time

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from stretch_core.vision.vision_topics import VisionFrames, VisionTopics
from stretch_grasp.action import MoveToPregrasp
from stretch_grasp.srv import DepthMap, PixelToPoint, PointToPixel
from stretch_grasp_nodes.geometry import rotate_pixel, unrotate_pixel

WINDOW = 'Click an object (1-4: camera, d: depth, space: stop, q: quit)'
MAX_HEIGHT = 900
MAX_ERROR = 0.05        # m; less accurate clicks have to be repeated
DEPTH_MAP_SIZE = (96, 60)
DEPTH_MAP_PERIOD = 2.0  # s
PROJECTION_TIMEOUT = 1.0  # s before asking again where the target is, if there was no answer
COLOR_RANGE = (0.4, 4.0)  # m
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
        self.depth_map = self.create_client(DepthMap, '/rgbd_lookup/depth_map')
        self.projector = self.create_client(PointToPixel, '/rgbd_lookup/point_to_pixel')
        self.target = None          # the 3D point clicked last, in the odometry frame
        self.doubtful = False       # whether it was too inaccurate to go to
        self.projection_sent = None  # when the request in flight for where it is was sent
        self.show_depth = True
        self.depth_requested = 0.0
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
        self.marker = None      # where the last click was, until the target is found in the image
        self.target_uv = None   # where the target is in this camera's image, as fractions of it
        self.tint = None
        self.status = ''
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
        self.request_projection(message.header.stamp)

    def request_projection(self, stamp):
        """Find the target in the image just received, as the robot may have moved since."""
        if (self.target is None or not self.projector.service_is_ready()
                or (self.projection_sent is not None
                    and time.monotonic() - self.projection_sent < PROJECTION_TIMEOUT)):
            return
        self.projection_sent = time.monotonic()
        camera, target = self.camera, self.target
        request = PointToPixel.Request(camera=camera, point=target, stamp=stamp, normalized=True)
        self.projector.call_async(request).add_done_callback(
            lambda future: self.on_projection(future, camera, target))

    def on_projection(self, future, camera, target):
        self.projection_sent = None
        response = future.result()
        if camera != self.camera or target is not self.target or not response.success:
            return
        self.marker = None
        self.target_uv = (response.u, response.v) if response.in_view else None

    def crosshair(self):
        """Where to draw the cross-hair in the window, or None."""
        if self.target_uv is None or self.image is None:
            return self.marker
        width, height = self.image_size
        x, y = rotate_pixel(self.target_uv[0] * width, self.target_uv[1] * height,
                            width, height, self.quarter_turns)
        return round(x * self.scale), round(y * self.scale)

    def request_depth(self):
        """Keep the tint up to date while the robot stands still."""
        if (not self.show_depth or self.goal_handle is not None or not self.depth_map.service_is_ready()
                or time.monotonic() - self.depth_requested < DEPTH_MAP_PERIOD):
            return
        self.depth_requested = time.monotonic()
        camera = self.camera
        columns, rows = DEPTH_MAP_SIZE
        self.depth_map.call_async(DepthMap.Request(camera=camera, columns=columns, rows=rows)).add_done_callback(
            lambda future: self.on_depth_map(future.result(), camera))

    def on_depth_map(self, response, camera):
        if camera != self.camera:
            return
        if not response.success:
            self.tint = None
            return
        columns, rows = DEPTH_MAP_SIZE
        distance = np.array(response.distance, dtype=np.float32).reshape(rows, columns) * 0.02
        error = np.array(response.error, dtype=np.float32).reshape(rows, columns) / 100
        usable = (distance > 0) & (error <= MAX_ERROR)
        near, far = np.log(COLOR_RANGE)
        level = 1 - (np.log(np.maximum(distance, 0.01)) - near) / (far - near)
        tint = cv2.applyColorMap(np.uint8(np.clip(level, 0, 1) * 255), cv2.COLORMAP_TURBO)
        tint[~usable] = 0
        self.tint = np.rot90(tint, self.quarter_turns)

    def draw(self):
        if self.image is None:
            view = np.zeros((480, 640, 3), dtype=np.uint8)
            self.scale = 1.0
        else:
            self.scale = min(MAX_HEIGHT / self.image.shape[0], 1.0)
            view = cv2.resize(self.image, None, fx=self.scale, fy=self.scale,
                              interpolation=cv2.INTER_AREA)
            if self.tint is not None and self.show_depth and self.goal_handle is None:
                tint = cv2.resize(self.tint, (view.shape[1], view.shape[0]), interpolation=cv2.INTER_NEAREST)
                view = cv2.addWeighted(view, 0.65, tint, 0.35, 0)
        crosshair = self.crosshair()
        if crosshair is not None:
            cv2.drawMarker(view, crosshair, (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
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
        last = self.crosshair()
        near_last = self.doubtful and last is not None and np.hypot(x - last[0], y - last[1]) < 15
        self.doubtful = False
        self.target = self.target_uv = None
        self.marker = (x, y)
        u, v = unrotate_pixel(x / self.scale, y / self.scale, *self.image_size, self.quarter_turns)
        request = PixelToPoint.Request(
            camera=self.camera, normalized=True,
            u=min(max(u / self.image_size[0], 0.0), 1.0), v=min(max(v / self.image_size[1], 0.0), 1.0))
        self.status = 'looking up depth'
        self.lookup.call_async(request).add_done_callback(
            lambda future: self.on_point(future.result(), near_last))

    def on_point(self, response, confirmed):
        if not response.success:
            self.status = response.message
            return
        self.target = response.point
        accuracy = f'{response.distance:.1f} m away, +-{100 * response.error:.0f} cm'
        if response.error > MAX_ERROR and not confirmed:
            self.doubtful = True
            self.status = f'{accuracy}: move closer, or click again to go anyway'
            return
        self.status = accuracy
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
            self.request_depth()
            self.draw()
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return
            if key == ord(' '):
                self.stop()
            elif key == ord('d'):
                self.show_depth = not self.show_depth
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
