"""Tests of the camera, depth and pose math."""

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo

from stretch_grasp_nodes.geometry import (
    compose_2d,
    front_surface,
    pixels_to_rays,
    point_from_depth_image,
    points_to_pixels,
    relative_2d,
    rotate_pixel,
    surfaces_along_rays,
    unrotate_pixel,
)

K = np.array([[515.0, 0, 960], [0, 515.0, 600], [0, 0, 1]])


@pytest.mark.parametrize('model, d', [
    ('equidistant', [0.02, -0.01, 0.003, -0.001]),
    ('plumb_bob', [0.05, -0.02, 0.001, 0.001, 0.0]),
    ('wide_angle', [0.1, 0.02, 1e-4, 1e-4, 0.001, 0.09, 0.01, 0.0, 1e-4, 0, 1e-4, 0, 0.001, 0.001]),
])
def test_pixels_to_rays_inverts_projection(model, d):
    info = CameraInfo(distortion_model=model, d=[float(x) for x in d], k=K.flatten().tolist())
    point = np.array([[[0.4, -0.3, 1.0]]])
    project = cv2.fisheye.projectPoints if model == 'equidistant' else cv2.projectPoints
    u, v = project(point, np.zeros(3), np.zeros(3), K, np.array(d))[0].reshape(2)
    assert pixels_to_rays([[u, v]], info)[0] == pytest.approx(point[0, 0], abs=1e-3)


@pytest.mark.parametrize('model, d', [
    ('equidistant', [0.02, -0.01, 0.003, -0.001]),
    ('plumb_bob', [0.05, -0.02, 0.001, 0.001, 0.0]),
    ('wide_angle', [0.1, 0.02, 1e-4, 1e-4, 0.001, 0.09, 0.01, 0.0, 1e-4, 0, 1e-4, 0, 0.001, 0.001]),
    ('', []),
])
def test_points_to_pixels_inverts_pixels_to_rays(model, d):
    info = CameraInfo(distortion_model=model, d=[float(x) for x in d], k=K.flatten().tolist())
    pixels = np.array([[960.0, 600.0], [1300.0, 350.0], [600.0, 900.0]])
    rays = pixels_to_rays(pixels, info)
    assert points_to_pixels(rays * 2.5, info) == pytest.approx(pixels, abs=1e-2)


def test_points_to_pixels_outside_the_camera_model():
    info = CameraInfo(distortion_model='equidistant', d=[0.0] * 4, k=K.flatten().tolist())
    pixels = points_to_pixels([[0.0, 0.0, -1.0], [20.0, 0.0, 1.0], [0.0, 0.0, 1.0]], info)
    assert np.isnan(pixels[:2]).all() and pixels[2] == pytest.approx([960, 600])
    with pytest.raises(ValueError):
        points_to_pixels([[0, 0, 1]], CameraInfo(distortion_model='omnidir', k=K.flatten().tolist()))


def test_pixels_to_rays_rejects_unknown_model():
    with pytest.raises(ValueError):
        pixels_to_rays([[0, 0]], CameraInfo(distortion_model='omnidir', k=K.flatten().tolist()))


def test_front_surface():
    wall, cup = [2.0, 2.01, 2.02, 2.03, 2.0, 2.01], [1.0, 1.01, 1.02, 1.03]
    assert front_surface(wall + cup, 4, 0.06) == pytest.approx(1.015)
    assert front_surface(wall + [0.5], 4, 0.06) == pytest.approx(2.01)  # 0.5 is a stray return
    assert front_surface([1.0, 1.5, 2.0, 2.5], 4, 0.06) is None
    assert front_surface([], 4, 0.06) is None


def test_surfaces_along_rays_picks_the_object_not_the_wall():
    y, x = np.mgrid[-1:1:0.02, -1:1:0.02]
    wall = np.stack([x.ravel(), y.ravel(), np.full(x.size, 2.0)], axis=1)
    near = (abs(x) < 0.05) & (abs(y) < 0.05)
    cup = np.stack([x[near], y[near], np.full(near.sum(), 1.0)], axis=1)
    behind = wall * [1, 1, -1]
    cloud = np.concatenate([wall, cup, behind])
    # At the cup, at the wall, just past the cup's edge, and outside what the camera covers.
    rays = np.array([[0, 0, 1.0], [0.3, 0, 1.0], [0.055, 0, 1.0], [np.nan, np.nan, 1.0]])
    distances, errors = surfaces_along_rays(cloud, rays, [1.0, 2.5])
    assert distances[:2] == pytest.approx([1, 2 * np.hypot(0.3, 1)], abs=0.03)
    assert (errors[:2] < 0.05).all() and errors[1] > errors[0]
    assert errors[2] > 0.5  # it could be either
    assert np.isnan(distances[3]) and np.isnan(errors[3])
    assert np.isnan(surfaces_along_rays(cup, rays[1:2], [1.0, 2.5])[0][0])
    assert np.isnan(surfaces_along_rays(np.empty((0, 3)), rays, [1.0, 2.5])[0]).all()


def test_point_from_depth_image():
    depth = np.zeros((400, 640), dtype=np.uint16)
    depth[:, :300] = 500
    ray = np.array([0.1, 0.2, 1.0])
    point, error = point_from_depth_image(depth, 100, 200, ray)
    assert point == pytest.approx([0.05, 0.1, 0.5]) and 0 < error < 0.03
    assert point_from_depth_image(depth, 305, 200, ray)[0] is not None  # a hole next to a surface
    assert point_from_depth_image(depth, 500, 200, ray) == (None, None)
    depth[:, 300:] = 2000
    assert point_from_depth_image(depth, 301, 200, ray)[1] > 1.0  # could be either side of the edge


@pytest.mark.parametrize('turns', [-1, 0, 1, 2, 3])
def test_unrotate_pixel_inverts_rot90(turns):
    image = np.arange(6 * 4).reshape(4, 6)
    rotated = np.rot90(image, turns)
    for v in range(rotated.shape[0]):
        for u in range(rotated.shape[1]):
            x, y = unrotate_pixel(u, v, 6, 4, turns)
            assert image[y, x] == rotated[v, u]


@pytest.mark.parametrize('turns', [-1, 0, 1, 2, 3])
def test_rotate_pixel_inverts_unrotate_pixel(turns):
    for u, v in [(0, 0), (5, 3), (2.5, 1.25)]:
        assert rotate_pixel(*unrotate_pixel(u, v, 6, 4, turns), 6, 4, turns) == pytest.approx((u, v))
        assert unrotate_pixel(*rotate_pixel(u, v, 6, 4, turns), 6, 4, turns) == pytest.approx((u, v))


def test_relative_2d_inverts_compose_2d():
    a, b = (1.0, -2.0, 2.5), (0.3, 0.7, 1.2)
    assert relative_2d(a, compose_2d(a, b)) == pytest.approx(b)
