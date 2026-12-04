"""Synthetic scenes built in HSV so the colour values are exact.

These are SYNTHETIC fixtures. Passing tests show the software logic behaves as
designed on these images; they do not show the Pi camera sees a real cup this way.
"""
import cv2
import numpy as np

W, H = 640, 480


def blank(bg_hsv=(100, 20, 200)):
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = bg_hsv
    return img


def draw_cup(hsv, cx=320, top=200, height=200, top_half=55, bottom_half=40, hue=178,
             peak_v=170, shadow_v=70, highlight=True, logo=True):
    """Tapered cylinder lit from the left: V falls off toward the right edge.

    Defaults reproduce the reported sample (H=178, S=255, V=170) on the lit side.
    """
    for y in range(top, top + height):
        t = (y - top) / height
        half = int(round(top_half + (bottom_half - top_half) * t))
        for x in range(cx - half, cx + half):
            u = (x - (cx - half)) / (2 * half)
            v = shadow_v + (peak_v - shadow_v) * float(np.clip(np.cos((u - 0.35) * np.pi), 0, 1))
            hsv[y, x] = (hue, 255, int(v))
    if highlight:  # specular stripe: bright and desaturated
        hsv[top:top + height, cx - 25:cx - 18] = (hue, 90, 245)
    if logo:       # white logo disc
        cv2.circle(hsv, (cx, top + height // 2 - 10), 30, (0, 0, 245), -1)
    return hsv


def to_bgr(hsv):
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def cup_scene(**kw):
    return to_bgr(draw_cup(blank(), **kw))
