"""Tank vision: red cup detection, tracking, and ROS 2-ready messages.

Package layout (camera I/O is isolated so everything else is testable on a laptop):
    config    - typed, JSON-loadable thresholds
    color     - HSV segmentation with correct hue wrap-around
    shape     - contour measurement and cup-shape gating with rejection reasons
    detector  - color + shape -> ranked Detection list
    tracker   - single-target tracker (confirm / coast / lose)
    messages  - plain-dict messages shaped like vision_msgs/Detection2D
    overlay   - drawing helpers
    sources   - Picamera2, image folder and video frame sources
"""

__version__ = "0.1.0"
