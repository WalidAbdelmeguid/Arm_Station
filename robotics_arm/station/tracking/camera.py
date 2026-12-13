"""Webcam capture and annotated frames for hand tracking."""

import logging
import threading
import time

import cv2

from .hand_control import Controller, draw_skeleton, list_cameras, open_camera
from .joint_control import GUIDE

logger = logging.getLogger(__name__)


class CameraLoop(threading.Thread):
    """Reads the webcam, runs the controller, keeps the latest JPEG."""

    DARK_LEVEL = 8  # mean brightness (0-255) below which the image counts as black

    def __init__(self, ctl: Controller):
        super().__init__(daemon=True)
        self.cap, self.index, self.ctl = None, 0, ctl
        self.cap_lock = threading.Lock()
        self.frame: bytes | None = None
        self.running = True
        self.error = None
        self.brightness = 255.0
        self._cameras = []

    @property
    def active(self) -> bool:
        return self.cap is not None

    @property
    def dark(self) -> bool:
        return self.active and self.error is None and self.brightness < self.DARK_LEVEL

    def cameras(self, refresh: bool) -> list[dict]:
        with self.cap_lock:
            if refresh:
                self._cameras = list_cameras()
            return self._cameras.copy()

    def close(self) -> None:
        with self.cap_lock:
            old, self.cap = self.cap, None
            self.error = None
            self.frame = None
            if old is not None:
                old.release()
            self.ctl.camera_lost()

    def switch(self, index: int) -> str | None:
        """Switch to another camera. Returns an error message, or None on success."""
        with self.cap_lock:
            if not self.running:
                return "The dashboard is shutting down"
            if self.active and index == self.index and self.error is None:
                return None
            self.ctl.prepare_camera()
            new = open_camera(index)
            if new is None:
                return (f"Cannot open camera {index}. It may be in use by another app; "
                        "for a phone or virtual camera, start streaming from its app first.")
            try:
                ok, _ = new.read()
            except cv2.error:
                ok = False
            if not ok:
                new.release()
                return f"Camera {index} opened but gives no frames"
            old, self.cap, self.index = self.cap, new, index
            if old is not None:
                old.release()
            self.frame = None
            self.ctl.hold_arm("Holding · camera changed")
            self.error = None
            self.brightness = 255.0
        return None

    def run(self) -> None:
        while self.running:
            delay = .25
            with self.cap_lock:
                if self.active:
                    try:
                        ok, frame = self.cap.read()
                        if ok:
                            self._publish(frame)
                            delay = .001
                        else:
                            self.error = "Camera read failed"
                            self.frame = None
                            self.ctl.camera_lost()
                    except (RuntimeError, ValueError, OSError, cv2.error):
                        logger.exception("Hand tracking failed")
                        self.cap.release()
                        self.cap = self.frame = None
                        self.error = "Tracking failed. Reopen the camera to try again."
                        self.ctl.camera_lost()
                else:
                    self.ctl.camera_lost()
            time.sleep(delay)

    def _publish(self, frame) -> None:
        self.error = None
        self.brightness += 0.2 * (float(frame[::8, ::8].mean()) - self.brightness)
        frame = cv2.flip(frame, 1)
        self.ctl.process(frame)
        height, width = frame.shape[:2]
        low, high = GUIDE
        cv2.rectangle(frame, (round(low * width), round(low * height)),
                      (round(high * width), round(high * height)), (175, 200, 175), 1, cv2.LINE_AA)
        draw_skeleton(frame, self.ctl.landmarks)
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            self.frame = buf.tobytes()

    def stop(self) -> None:
        self.running = False
        self.close()
