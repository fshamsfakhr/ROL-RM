"""Optional RGB preview shared by the two ROS nodes."""

import ctypes
import os

import cv2
import numpy as np


def draw_box(frame, box, *, label, min_label_y=0):
    if box is None:
        return frame
    h, w = frame.shape[:2]
    x1, x2 = (round(w * (box.cx + sign * box.width / 2)) for sign in (-1, 1))
    y1, y2 = (round(h * (box.cy + sign * box.height / 2)) for sign in (-1, 1))
    if not frame.flags.writeable:
        frame = frame.copy()
    color = (0, 255, 0)
    cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
    label_y = y1 - 6 if y1 >= 22 else y1 + 20
    cv2.putText(frame, f"{label} {box.score:.2f}", (x1, max(min_label_y, label_y)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
    return frame


def position_label(caption, xyz):
    if xyz is None:
        return f"{caption} | Waiting for data"
    x, y, z = xyz
    return f"{caption} (world m)  X {x:.3f}  Y {y:.3f}  Z {z:.3f}"


def draw_positions(preview, xyz, average, truth):
    if not preview.flags.writeable:
        preview = preview.copy()
    bottom = preview.shape[0] - 12
    white, red = (255, 255, 255), (64, 64, 255)
    labels = [(position_label("Ground truth", truth), 24, red),
              (position_label("Average", average), bottom, white)]
    if xyz is not None:
        labels.append((position_label("Current", xyz), bottom - 24, white))
    for label, y, color in labels:
        (width, height), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .52, 1)
        cv2.rectangle(preview, (5, y - height - 4), (width + 15, y + baseline), (18, 18, 18), -1)
        cv2.putText(preview, label, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .52, color, 1, cv2.LINE_AA)
    return preview


class RGBWindow:
    def __init__(self, title):
        self.title = title
        cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
        waiting = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(waiting, "Waiting for RGB...", (30, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        self.show(waiting)

    def show(self, frame):
        cv2.imshow(self.title, frame)

    def is_open(self):
        key = cv2.waitKey(1) & 0xFF
        try:
            return key not in (ord("q"), ord("Q"), 27) and cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) > 0
        except cv2.error:
            return False

    def close(self):
        try:
            cv2.destroyWindow(self.title)
        except cv2.error:
            pass  # The user may already have closed the window.


def desktop_window(title):
    # Qt can abort the whole process if DISPLAY is set but its X server is unreachable.
    if os.environ.get("DISPLAY"):
        try:
            x11 = ctypes.CDLL("libX11.so.6")
            x11.XOpenDisplay.restype = ctypes.c_void_p
            display = x11.XOpenDisplay(None)
            if display:
                x11.XCloseDisplay(ctypes.c_void_p(display))
                return RGBWindow(title)
        except (OSError, cv2.error):
            pass
    print("RGB preview unavailable on this display.", flush=True)
    return None


def observe_2d(job, node, frame, box, detections):
    job.detections = detections
    if node.window:
        node.window.show(draw_box(frame, box, label=job.name, min_label_y=46))
    if box and job.streak >= 3:
        node.finish(job, f"Tracked {job.name} in 2D only. No robot motion.", success=True)
