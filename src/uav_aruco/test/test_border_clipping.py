"""Whether a rejected candidate runs into the edge of the image.

A marker hanging off the frame is never decoded, only rejected, so this is
the one place that failure could show. Measured against the hover run it did
NOT explain anything: 1 of 10 rejected candidates touched the border, and
that one was a three-pixel blob. The check is kept because the failure mode
is real, and reported as a plain count rather than a diagnosis.
"""
import numpy as np
import pytest

from uav_aruco.detection import touches_border


WIDTH, HEIGHT = 640, 480


def quad(x0, y0, x1, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=np.float32)


def test_a_marker_clear_of_every_edge_does_not_touch_the_border():
    assert touches_border(quad(200, 100, 400, 300), WIDTH, HEIGHT) is False


def test_the_logged_decoded_frames_are_not_flagged():
    """node 23 spanned y 15..236, node 24 y 9..223 -- both decoded fine."""
    assert touches_border(quad(180, 15, 350, 236), WIDTH, HEIGHT) is False
    assert touches_border(quad(180, 9, 343, 223), WIDTH, HEIGHT) is False


def test_running_off_the_top_is_flagged():
    assert touches_border(quad(180, -40, 350, 180), WIDTH, HEIGHT) is True


@pytest.mark.parametrize("box", [
    quad(0, 100, 200, 300),          # left edge
    quad(440, 100, 639, 300),        # right edge
    quad(200, 300, 400, 479),        # bottom edge
])
def test_every_edge_counts(box):
    assert touches_border(box, WIDTH, HEIGHT) is True


def test_the_margin_catches_a_marker_only_just_inside():
    """One pixel of white quiet zone is not a quiet zone."""
    assert touches_border(quad(200, 1, 400, 200), WIDTH, HEIGHT) is True
    assert touches_border(quad(200, 1, 400, 200), WIDTH, HEIGHT, margin=0) is False
