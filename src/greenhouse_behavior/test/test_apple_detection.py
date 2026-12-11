import cv2
import numpy as np
import pytest
from greenhouse_behavior.apple_detection import RIPE, UNRIPE, detect, position_in_camera

# Colors sampled from the Gazebo camera (BGR): shaded west faces and sunlit east faces
FOLIAGE = (47, 83, 47)
FOLIAGE_LIT = (76, 127, 76)
PLANTER = (52, 68, 83)
PLANTER_LIT = (83, 106, 128)
RIPE_SHADED = (25, 28, 109)
RIPE_LIT = (46, 51, 177)
UNRIPE_SHADED = (25, 112, 91)
WALL = (128, 122, 122)


def scene(lit=False):
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = FOLIAGE_LIT if lit else FOLIAGE
    img[320:] = PLANTER_LIT if lit else PLANTER
    return img


def apple(img, color, center, radius=32):
    cv2.circle(img, center, radius, color, -1)
    return img


def labels(img):
    return [d.label for d in detect(img)[0]]


@pytest.mark.parametrize("lit", [False, True])
def test_background_ignored(lit):
    img = scene(lit)
    img[100:200, 250:400] = WALL
    assert labels(img) == []


@pytest.mark.parametrize("color", [RIPE_SHADED, RIPE_LIT])
def test_ripe_apple(color):
    assert labels(apple(scene(), color, (320, 240))) == [RIPE]


def test_all_apples_counted_left_to_right():
    img = scene()
    for x, color in [(500, RIPE_SHADED), (100, RIPE_SHADED), (300, UNRIPE_SHADED)]:
        apple(img, color, (x, 240))
    assert labels(img) == [RIPE, UNRIPE, RIPE]


def test_only_unripe_apples_give_no_ripe_detection():
    img = apple(apple(scene(), UNRIPE_SHADED, (200, 240)), UNRIPE_SHADED, (450, 200))
    assert labels(img) == [UNRIPE, UNRIPE]


def test_apple_cut_by_image_edge():
    img = apple(scene(), RIPE_SHADED, (10, 240))
    assert labels(img) == [RIPE]


def test_red_rectangle_is_not_an_apple():
    img = scene()
    img[150:300, 200:300] = RIPE_SHADED
    assert labels(img) == []


def test_tiny_blob_is_noise():
    assert labels(apple(scene(), RIPE_SHADED, (320, 240), radius=5)) == []


def test_position_from_apple_size():
    fx = fy = 420.9
    det = detect(apple(scene(), RIPE_SHADED, (420, 240), radius=30))[0][0]
    x, y, z = position_in_camera(det, fx, fy, 320.0, 240.0, apple_radius=0.04)
    assert z == pytest.approx(fx * 0.08 / det.diameter)
    assert z == pytest.approx(0.56, abs=0.03)  # 60 px wide apple of 8 cm
    assert x == pytest.approx(100 * z / fx, abs=0.01)  # right of the image centre
    assert y == pytest.approx(0.0, abs=0.01)
