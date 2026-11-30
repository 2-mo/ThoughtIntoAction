"""Plain USB (UVC/V4L2) RGB camera, opened through OpenCV.

No vendor SDK is involved: the driver resolves a stable device path, reads BGR
frames and counts them itself. There is no depth stream and no IMU, so the
shared camera service reports both as absent for this camera.
"""
from __future__ import annotations

import time
from pathlib import Path

BY_ID = Path("/dev/v4l/by-id")


class UvcCamera:
    def __init__(self, serial, device=None, width=640, height=480, fps=30, *, model=None):
        if not serial:
            raise ValueError("Set cameras.<camera_id>.serial; camera selection must be explicit")
        if not 1 <= fps <= 120 or width < 1 or height < 1:
            raise ValueError("Invalid UVC camera dimensions/rate")
        self.serial = str(serial)
        self.device = None if device in (None, "") else str(device)
        self.width, self.height, self.fps = int(width), int(height), int(fps)
        self.model = str(model or "UVC")
        self.capture = None
        self.number = 0

    def resolve_device(self):
        """An explicit path, or the by-id link whose name is the USB serial."""
        if self.device:
            return self.device
        if self.serial.startswith("/dev/"):
            return self.serial
        link = BY_ID / f"usb-{self.serial}-video-index0"
        if link.exists():
            return str(link)
        raise RuntimeError(
            f"相机未连接：{self.serial}（需要 device 路径，"
            f"或 {link} 存在）")

    def __enter__(self):
        import cv2

        path = self.resolve_device()
        capture = cv2.VideoCapture(path, cv2.CAP_V4L2)
        if not capture.isOpened():
            capture.release()
            raise RuntimeError(f"相机未连接：{path}")
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        capture.set(cv2.CAP_PROP_FPS, self.fps)
        ok, frame = capture.read()
        if not ok or frame is None:
            capture.release()
            raise RuntimeError(f"没有取到画面：{path}")
        height, width = frame.shape[:2]
        if (width, height) != (self.width, self.height):
            capture.release()
            raise ValueError(
                f"UVC 相机输出 {width}x{height}，与配置 {self.width}x{self.height} 不一致")
        self.capture = capture
        self.number = 0
        self.metadata = {
            "serial": self.serial, "model": self.model,
            "width": self.width, "height": self.height, "fps": self.fps,
            "format": "bgr8", "frame": "color_optical", "device": path,
            "host_clock": "monotonic_ns at frame receipt (not exposure time)",
        }
        return self

    def read(self):
        if self.capture is None:
            raise RuntimeError("UVC camera is not open")
        ok, frame = self.capture.read()
        if not ok or frame is None:
            raise RuntimeError("UVC frame read failed")
        self.number += 1
        return {"image": frame, "frame_number": self.number,
                "host_received_monotonic_ns": time.monotonic_ns()}

    def __exit__(self, *exc):
        if self.capture is not None:
            self.capture.release()
            self.capture = None
