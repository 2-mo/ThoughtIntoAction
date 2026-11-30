"""UVC driver: device resolution, metadata identity and frame counting."""
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from embodied.contracts.registry import Registry
from embodied.devices.sensors.service import CameraService
from embodied.devices.sensors.uvc import UvcCamera


class FakeCapture:
    def __init__(self, shape=(480, 640), opened=True):
        self.shape = shape
        self.opened = opened
        self.released = False
        self.reads = 0

    def isOpened(self):
        return self.opened

    def set(self, *_):
        return True

    def read(self):
        self.reads += 1
        return True, np.zeros((*self.shape, 3), np.uint8)

    def release(self):
        self.released = True


def fake_cv2(capture):
    return SimpleNamespace(
        VideoCapture=lambda path, backend: capture,
        CAP_V4L2=1, CAP_PROP_FRAME_WIDTH=3, CAP_PROP_FRAME_HEIGHT=4, CAP_PROP_FPS=5,
    )


class DriverTests(unittest.TestCase):
    def test_metadata_matches_the_configured_identity_and_frames_are_counted(self):
        capture = FakeCapture()
        with patch.dict(sys.modules, {"cv2": fake_cv2(capture)}):
            with UvcCamera("cam-1", "fake-node", 640, 480, 30) as camera:
                self.assertEqual(camera.metadata["serial"], "cam-1")
                self.assertEqual((camera.metadata["width"], camera.metadata["height"],
                                  camera.metadata["fps"]), (640, 480, 30))
                first, second = camera.read(), camera.read()
        self.assertEqual((first["frame_number"], second["frame_number"]), (1, 2))
        self.assertEqual(first["image"].shape, (480, 640, 3))
        self.assertTrue(capture.released)

    def test_a_resolution_mismatch_is_refused_instead_of_recorded(self):
        capture = FakeCapture(shape=(240, 320))
        with patch.dict(sys.modules, {"cv2": fake_cv2(capture)}):
            with self.assertRaisesRegex(ValueError, "320x240"):
                UvcCamera("cam-1", "fake-node", 640, 480, 30).__enter__()
        self.assertTrue(capture.released)

    def test_serial_resolves_to_the_stable_by_id_link(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "usb-cam-1-video-index0").touch()
            with patch("embodied.devices.sensors.uvc.BY_ID", root):
                camera = UvcCamera("cam-1")
                self.assertEqual(camera.resolve_device(), str(root / "usb-cam-1-video-index0"))
                explicit = UvcCamera("cam-1", "/dev/video9")
                self.assertEqual(explicit.resolve_device(), "/dev/video9")
                with self.assertRaisesRegex(RuntimeError, "cam-2"):
                    UvcCamera("cam-2").resolve_device()


class RegistrationTests(unittest.TestCase):
    def test_service_and_client_plugins_are_registered(self):
        registry = Registry()
        device = registry.spec("camera_device", "uvc")
        client = registry.spec("camera", "uvc")
        self.assertTrue(device.hardware)
        self.assertNotIn("intrinsics", device.capabilities)
        self.assertIn("shared-service", client.capabilities)

    def test_service_accepts_a_uvc_camera_entry(self):
        service = CameraService({"usb_rgb": {
            "driver": "uvc", "serial": "cam-1", "width": 640, "height": 480,
            "fps": 30, "enabled": False,
        }})
        try:
            self.assertEqual(service.dispatch({"command": "monitor", "camera_id": "usb_rgb"})
                             ["camera"]["id"], "usb_rgb")
        finally:
            service.close()


if __name__ == "__main__":
    unittest.main()
