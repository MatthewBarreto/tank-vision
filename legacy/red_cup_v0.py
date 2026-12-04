"""Raspberry Pi tank vision: red cup candidate detection.

LEGACY v0 (as pasted in chat, 2026-12-04). Kept unchanged for reference and so
tests can demonstrate its failure modes. Do not extend; use tank_vision/.
NOTE: run command used on the Pi was `python3 yellow_detection.py`; confirm the
file on the Pi actually contains this code.
"""

import cv2
import numpy as np

WIDTH = 640
HEIGHT = 480
WINDOW = "TANK VISION - CUP RECOGNITION"

MIN_AREA = 1200
MIN_ASPECT_RATIO = 1.0
MAX_ASPECT_RATIO = 3.5
MIN_EXTENT = 0.35
MAX_EXTENT = 0.95
MIN_SOLIDITY = 0.65

current_hsv = None


def inspect_color(event, x, y, flags, param):
    global current_hsv
    if event == cv2.EVENT_LBUTTONDOWN:
        if current_hsv is not None:
            h, s, v = (int(n) for n in current_hsv[y, x])
            print(f"Sample at X={x}, Y={y} | H={h}, S={s}, V={v}", flush=True)


def make_mask(hsv):
    lower_red1 = np.array([0, 70, 45])
    upper_red1 = np.array([20, 255, 255])
    # Tuned using actual Starbucks cup. Observed: H=178-179, S=255, V=169-170
    lower_red2 = np.array([174, 180, 120])
    upper_red2 = np.array([180, 255, 220])
    mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
    mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
    mask = cv2.bitwise_or(mask1, mask2)
    kernel = np.ones((7, 7), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return mask


def find_candidates(mask):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < MIN_AREA:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if w <= 0 or h <= 0:
            continue
        aspect = h / w
        extent = area / (w * h)
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        if hull_area <= 0:
            continue
        solidity = area / hull_area
        shape_match = (
            MIN_ASPECT_RATIO <= aspect <= MAX_ASPECT_RATIO
            and MIN_EXTENT <= extent <= MAX_EXTENT
            and solidity >= MIN_SOLIDITY
        )
        if shape_match:
            candidates.append((area, x, y, w, h, aspect, solidity))
    return candidates


def main():
    global current_hsv
    from picamera2 import Picamera2

    camera = Picamera2()
    config = camera.create_preview_configuration(main={"format": "RGB888", "size": (WIDTH, HEIGHT)})
    camera.configure(config)
    cv2.namedWindow(WINDOW)
    cv2.namedWindow("RED COLOR MASK")
    cv2.setMouseCallback(WINDOW, inspect_color)
    try:
        camera.start()
        print("TANK VISION SYSTEM STARTED")
        print("Click red cup surface to sample HSV.")
        print("Press Q to quit.")
        while True:
            frame = camera.capture_array()
            current_hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = make_mask(current_hsv)
            candidates = find_candidates(mask)
            if candidates:
                best = max(candidates, key=lambda candidate: candidate[0])
                area, x, y, w, h, aspect, solidity = best
                center_x = x + w // 2
                center_y = y + h // 2
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(frame, (center_x, center_y), 5, (255, 0, 0), -1)
                cv2.putText(frame, "CUP CANDIDATE", (x, max(20, y - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                print(f"CUP SHAPE DETECTED | X={center_x}, Y={center_y} | Area={int(area)} | "
                      f"Aspect={aspect:.2f} | Solidity={solidity:.2f}", flush=True)
            else:
                print("NO CUP SHAPE", flush=True)
            cv2.imshow(WINDOW, frame)
            cv2.imshow("RED COLOR MASK", mask)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        print("Camera interrupted by user.")
    finally:
        camera.stop()
        cv2.destroyAllWindows()
        print("TANK VISION SYSTEM STOPPED")


if __name__ == "__main__":
    main()
