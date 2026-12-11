"""Ripe (red) and unripe (yellow-green) apple detection with HSV masks.

Pure OpenCV, no ROS, so it can be unit tested. Ported from the midterm color detection
(Mobile-Robotics-Projesi, behavior/color_detection.py): color tells ripe from unripe, a round
shape tells an apple from other blobs. Unlike the midterm it returns every apple in view, not only
the largest one, because the harvest picks them one by one.

Colors in the Gazebo camera (HSV, OpenCV ranges H 0-179, S/V 0-255):
    foliage       H ~60  S ~110
    planter       H ~15  S ~95
    ripe apple    H ~0   S ~200
    unripe apple  H ~40  S >150   (yellow-green, so the hue is well apart from the foliage)
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

RIPE, UNRIPE = "ripe", "unripe"


@dataclass
class HsvThresholds:
    # Red wraps around hue 0, so two hue bands are used
    red_hue_low_max: int = 10
    red_hue_high_min: int = 170
    red_sat_min: int = 120  # rejects the brown planters (S ~95)
    unripe_hue_min: int = 25  # above the planters (H ~15)
    unripe_hue_max: int = 50  # below the foliage (H ~60)
    unripe_sat_min: int = 120  # rejects the foliage (S ~110) and the grey walls
    val_min: int = 40


DEFAULT_THRESHOLDS = HsvThresholds()


@dataclass
class Detection:
    label: str  # RIPE or UNRIPE
    cx: float  # centroid in pixels
    cy: float
    diameter: float  # pixels; the larger side of the box, so an apple cut by the image edge counts
    bbox: tuple  # x, y, w, h


def _clean(mask):
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def color_masks(bgr, thresholds=DEFAULT_THRESHOLDS):
    """{RIPE: mask, UNRIPE: mask}, binary uint8 (0/255) masks with small noise removed."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    t = thresholds
    red_low = cv2.inRange(hsv, (0, t.red_sat_min, t.val_min), (t.red_hue_low_max, 255, 255))
    red_high = cv2.inRange(hsv, (t.red_hue_high_min, t.red_sat_min, t.val_min), (179, 255, 255))
    unripe = cv2.inRange(
        hsv, (t.unripe_hue_min, t.unripe_sat_min, t.val_min), (t.unripe_hue_max, 255, 255)
    )
    return {RIPE: _clean(cv2.bitwise_or(red_low, red_high)), UNRIPE: _clean(unripe)}


def is_round(contour, touches_edge):
    """A sphere is a circle in the image. An apple cut by the image edge is only half a circle,
    so there only the fill of its box is checked."""
    area = cv2.contourArea(contour)
    perimeter = cv2.arcLength(contour, True)
    if perimeter == 0:
        return False
    _, _, w, h = cv2.boundingRect(contour)
    extent = area / (w * h)  # circle ~0.79, rectangle 1.0
    if touches_edge:
        return 0.55 < extent < 0.9
    circularity = 4 * math.pi * area / perimeter**2  # circle 1.0, square 0.79
    return circularity > 0.7 and extent < 0.9


def detect(bgr, thresholds=DEFAULT_THRESHOLDS, min_area=150.0):
    """Return (list of Detection sorted left to right, masks)."""
    masks = color_masks(bgr, thresholds)
    h, w = bgr.shape[:2]
    found = []
    for label, mask in masks.items():
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour) < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            touches_edge = x <= 0 or y <= 0 or x + bw >= w or y + bh >= h
            if not is_round(contour, touches_edge):
                continue
            m = cv2.moments(contour)
            found.append(
                Detection(
                    label=label,
                    cx=m["m10"] / m["m00"],
                    cy=m["m01"] / m["m00"],
                    diameter=float(max(bw, bh)),
                    bbox=(x, y, bw, bh),
                )
            )
    found.sort(key=lambda d: d.cx)
    return found, masks


def position_in_camera(det, fx, fy, cx0, cy0, apple_radius):
    """(x, y, z) of the apple centre in the optical frame (z forward, x right, y down), metres.

    Pinhole model: the apple's real size is known, so its distance follows from its size in the
    image: z = fx * diameter / diameter_px.
    """
    z = fx * 2 * apple_radius / det.diameter
    return (det.cx - cx0) * z / fx, (det.cy - cy0) * z / fy, z


# Box colors (BGR) for the debug image
_DRAW = {RIPE: (0, 255, 255), UNRIPE: (255, 255, 0)}


def draw_debug(bgr, detections, masks):
    """Camera image with the detections drawn on it and the masks as an inset (top-right)."""
    out = bgr.copy()
    h, w = out.shape[:2]
    for det in detections:
        x, y, bw, bh = det.bbox
        color = _DRAW[det.label]
        cv2.rectangle(out, (x, y), (x + bw, y + bh), color, 2)
        cv2.circle(out, (int(det.cx), int(det.cy)), 3, color, -1)
        cv2.putText(
            out, det.label.upper(), (x, max(y - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2
        )
    ripe = sum(d.label == RIPE for d in detections)
    unripe = len(detections) - ripe
    summary = f"ripe: {ripe}  unripe: {unripe}"
    cv2.putText(out, summary, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    # Mask inset: ripe mask in red, unripe mask in yellow-green
    inset = np.zeros((h, w, 3), np.uint8)
    inset[masks[RIPE] > 0] = (0, 0, 255)
    inset[masks[UNRIPE] > 0] = (0, 220, 140)
    out[0 : h // 4, w - w // 4 : w] = cv2.resize(inset, (w // 4, h // 4))
    cv2.rectangle(out, (w - w // 4, 0), (w - 1, h // 4), (255, 255, 255), 1)
    return out
