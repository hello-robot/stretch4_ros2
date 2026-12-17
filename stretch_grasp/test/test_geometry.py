"""Tests of the camera, depth and pose math."""

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo

from stretch_grasp_nodes.geometry import (
    compose_2d,
    front_surface,
    pixel_to_ray,
    point_along_ray,
    point_from_depth_image,
    relative_2d,
    unrotate_pixel,
)

K = np.array([[515.0, 0, 960], [0, 515.0, 600], [0, 0, 1]])


@pytest.mark.parametrize('model, d', [
    ('equidistant', [0.02, -0.01, 0.003, -0.001]),
    ('plumb_bob', [0.05, -0.02, 0.001, 0.001, 0.0]),
    ('wide_angle', [0.1, 0.02, 1e-4, 1e-4, 0.001, 0.09, 0.01, 0.0, 1e-4, 0, 1e-4, 0, 0.001, 0.001]),
])
def test_pixel_to_ray_inverts_projection(model, d):
    info = CameraInfo(distortion_model=model, d=[float(x) for x in d], k=K.flatten().tolist())
    point = np.array([[[0.4, -0.3, 1.0]]])
    project = cv2.fisheye.projectPoints if model == 'equidistant' else cv2.projectPoints
    u, v = project(point, np.zeros(3), np.zeros(3), K, np.array(d))[0].reshape(2)
    assert pixel_to_ray(u, v, info) == pytest.approx(point[0, 0], abs=1e-3)


def test_pixel_to_ray_rejects_unknown_model():
    with pytest.raises(ValueError):
        pixel_to_ray(0, 0, CameraInfo(distortion_model='omnidir', k=K.flatten().tolist()))


def test_front_surface():
    wall, cup = [2.0, 2.01, 2.02, 2.03, 2.0, 2.01], [1.0, 1.01, 1.02, 1.03]
    assert front_surface(wall + cup, 4, 0.06) == pytest.approx(1.015)
    assert front_surface(wall + [0.5], 4, 0.06) == pytest.approx(2.01)  # 0.5 is a stray return
    assert front_surface([1.0, 1.5, 2.0, 2.5], 4, 0.06) is None
    assert front_surface([], 4, 0.06) is None


def test_point_along_ray_picks_the_object_not_the_wall():
    y, x = np.mgrid[-1:1:0.02, -1:1:0.02]
    wall = np.stack([x.ravel(), y.ravel(), np.full(x.size, 2.0)], axis=1)
    near = (abs(x) < 0.05) & (abs(y) < 0.05)
    cup = np.stack([x[near], y[near], np.full(near.sum(), 1.0)], axis=1)
    behind = wall * [1, 1, -1]
    cloud = np.concatenate([wall, cup, behind])
    assert point_along_ray(cloud, np.array([0, 0, 1.0]), [1.0, 2.5]) == pytest.approx([0, 0, 1], abs=0.01)
    ray = np.array([0.3, 0, 1.0])
    assert point_along_ray(cloud, ray, [1.0, 2.5]) == pytest.approx([0.6, 0, 2], abs=0.05)
    assert point_along_ray(cup, ray, [1.0, 2.5]) is None


def test_point_from_depth_image():
    depth = np.zeros((400, 640), dtype=np.uint16)
    depth[:, :300] = 500
    ray = np.array([0.1, 0.2, 1.0])
    assert point_from_depth_image(depth, 100, 200, ray) == pytest.approx([0.05, 0.1, 0.5])
    assert point_from_depth_image(depth, 305, 200, ray) is not None  # a hole next to a surface
    assert point_from_depth_image(depth, 500, 200, ray) is None


@pytest.mark.parametrize('turns', [-1, 0, 1, 2, 3])
def test_unrotate_pixel_inverts_rot90(turns):
    image = np.arange(6 * 4).reshape(4, 6)
    rotated = np.rot90(image, turns)
    for v in range(rotated.shape[0]):
        for u in range(rotated.shape[1]):
            x, y = unrotate_pixel(u, v, 6, 4, turns)
            assert image[y, x] == rotated[v, u]


def test_relative_2d_inverts_compose_2d():
    a, b = (1.0, -2.0, 2.5), (0.3, 0.7, 1.2)
    assert relative_2d(a, compose_2d(a, b)) == pytest.approx(b)
