"""Detect tabletop shapes and select the highest-confidence match per frame."""

import argparse
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


MODEL_IMAGE_SIZE = 640
MODEL_CONFIDENCE = 0.25
MODEL_NMS_IOU = 0.6
MIN_MASK_AREA = 300  # Square pixels
MAX_MASK_FRACTION = 0.75  # Skip candidates covering most of the tabletop crop
MASK_SMOOTHING_SIZE = 5  # Positive odd kernel size
POLYGON_EPSILON = 0.025  # Fraction of the hull perimeter
MIN_SOLIDITY = 0.94  # Contour area divided by convex hull area
SQUARE_MIN_SIDE_RATIO = 0.82  # Shortest side divided by longest side
SQUARE_ANGLE_TOLERANCE = 15  # Degrees away from 90
CIRCLE_MIN_CIRCULARITY = 0.88
CIRCLE_MIN_ASPECT_RATIO = 0.88  # Shorter side divided by longer side of the rotated bounding box

PREVIEW_WINDOW = "Webcam Shape Detector"
QUIT_KEYS = (ord("q"), ord("Q"))


@dataclass(frozen=True)
class ShapeDetection:
    label: str
    confidence: float
    bounds: tuple[int, int, int, int]  # x, y, width, height in frame pixels


def load_model(weights: str | Path):
    """Load FastSAM from a local weights file."""
    os.environ["YOLO_OFFLINE"] = "true"
    from ultralytics import FastSAM

    weights = Path(weights)
    if not weights.is_file():
        raise FileNotFoundError(f"Local weights not found: {weights}")
    return FastSAM(str(weights.resolve()))


def is_square(polygon: np.ndarray) -> bool:
    corners = polygon.reshape(4, 2).astype(float)
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    if lengths.min() < SQUARE_MIN_SIDE_RATIO * lengths.max():
        return False

    previous_edges = np.roll(edges, 1, axis=0)
    previous_lengths = np.roll(lengths, 1)
    cosines = np.sum(-previous_edges * edges, axis=1) / (previous_lengths * lengths)
    max_abs_cosine = math.sin(math.radians(SQUARE_ANGLE_TOLERANCE))
    return bool(np.all(np.abs(cosines) <= max_abs_cosine))


def classify_contour(contour: np.ndarray, area: float) -> str:
    hull = cv2.convexHull(contour)
    if area < MIN_SOLIDITY * cv2.contourArea(hull):
        return "Unknown"

    perimeter = cv2.arcLength(hull, True)
    polygon = cv2.approxPolyDP(hull, POLYGON_EPSILON * perimeter, True)
    if len(polygon) == 3:
        return "Triangle"
    if len(polygon) == 4:
        return "Square" if is_square(polygon) else "Unknown"

    circularity = 4 * math.pi * area / perimeter**2
    width, height = cv2.minAreaRect(hull)[1]
    aspect_ratio = min(width, height) / max(width, height)
    if circularity >= CIRCLE_MIN_CIRCULARITY and aspect_ratio >= CIRCLE_MIN_ASPECT_RATIO:
        return "Circle"
    return "Unknown"


def measure_masks(
    masks: np.ndarray, confidences: np.ndarray, offset: tuple[int, int],
) -> list[ShapeDetection]:
    detections = []
    offset_x, offset_y = offset
    for mask, confidence in zip(masks, confidences, strict=True):
        mask = cv2.medianBlur(mask.astype(np.uint8, copy=False), MASK_SMOOTHING_SIZE)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue

        contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(contour)
        if area < MIN_MASK_AREA or area > MAX_MASK_FRACTION * mask.size:
            continue

        x, y, width, height = cv2.boundingRect(contour)
        if x == 0 or y == 0 or x + width == mask.shape[1] or y + height == mask.shape[0]:
            continue  # The candidate is clipped or part of the background.

        label = classify_contour(contour, area)
        if label != "Unknown":
            bounds = (x + offset_x, y + offset_y, width, height)
            detections.append(ShapeDetection(label, float(confidence), bounds))
    return detections


def detect_shape_instances(
    model, frame: np.ndarray, roi: tuple[int, int, int, int] | None = None
) -> list[ShapeDetection]:
    frame_height, frame_width = frame.shape[:2]
    x, y, width, height = roi if roi is not None else (0, 0, frame_width, frame_height)
    if x < 0 or y < 0 or width <= 0 or height <= 0 or x + width > frame_width or y + height > frame_height:
        raise ValueError(f"Tabletop crop must fit within the {frame_width}x{frame_height} frame.")

    crop = frame[y:y + height, x:x + width]
    result = model.predict(
        source=crop,
        device="cpu",
        imgsz=MODEL_IMAGE_SIZE,
        conf=MODEL_CONFIDENCE,
        iou=MODEL_NMS_IOU,
        retina_masks=True,
        save=False,
        save_crop=False,
        show=False,
        verbose=False,
    )[0]
    if result.masks is None:
        return []
    masks = result.masks.data.cpu().numpy()
    confidences = result.boxes.conf.cpu().numpy()
    return measure_masks(masks, confidences, (x, y))


def best_shape_label(detections: list[ShapeDetection]) -> str | None:
    best = max(detections, key=lambda detection: detection.confidence, default=None)
    return best.label if best is not None else None


def detect_shapes(
    model, frame: np.ndarray, roi: tuple[int, int, int, int] | None = None
) -> str | None:
    """Return the highest-confidence recognized shape label, or None."""
    return best_shape_label(detect_shape_instances(model, frame, roi))


def read_frame(camera: cv2.VideoCapture, camera_index: int) -> np.ndarray:
    success, frame = camera.read()
    if not success or frame is None:
        raise OSError(f"Could not read a frame from webcam {camera_index}.")
    return frame


def draw_detections(frame: np.ndarray, detections: list[ShapeDetection]) -> np.ndarray:
    preview = frame.copy()
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.55
    color = (70, 240, 70)
    padding = 4
    for detection in detections:
        x, y, width, height = detection.bounds
        cv2.rectangle(preview, (x, y), (x + width - 1, y + height - 1), color, 2)

        label = f"{detection.label} {detection.confidence:.1%}"
        (text_width, text_height), baseline = cv2.getTextSize(label, font, scale, 1)
        label_width = text_width + 2 * padding
        label_height = text_height + baseline + 2 * padding
        label_x = max(0, min(x, frame.shape[1] - label_width))
        label_y = y - label_height if y >= label_height else y
        cv2.rectangle(
            preview, (label_x, label_y),
            (label_x + label_width - 1, label_y + label_height - 1), color, cv2.FILLED,
        )
        cv2.putText(
            preview, label, (label_x + padding, label_y + padding + text_height),
            font, scale, (0, 0, 0), 1, cv2.LINE_AA,
        )
    return preview


def show_preview(frame: np.ndarray, status: str) -> None:
    preview = cv2.copyMakeBorder(frame, 0, 30, 0, 0, cv2.BORDER_CONSTANT, value=(24, 24, 24))
    cv2.putText(
        preview, status, (8, frame.shape[0] + 21), cv2.FONT_HERSHEY_SIMPLEX,
        0.5, (255, 255, 255), 1, cv2.LINE_AA,
    )
    cv2.imshow(PREVIEW_WINDOW, preview)


def preview_key(delay: int = 1) -> int:
    key = cv2.waitKey(delay) & 0xFF
    try:
        if cv2.getWindowProperty(PREVIEW_WINDOW, cv2.WND_PROP_VISIBLE) >= 1:
            return key
    except cv2.error:
        pass  # A closed window may no longer have a native handle.
    return ord("q")


def detect_and_print(
    model, frame: np.ndarray, roi: tuple[int, int, int, int] | None,
) -> list[ShapeDetection]:
    detections = detect_shape_instances(model, frame, roi)
    print(best_shape_label(detections) or "No recognized shape", flush=True)
    return detections


def run_preview(
    camera: cv2.VideoCapture, camera_index: int, model, roi: tuple[int, int, int, int] | None,
) -> None:
    frame = read_frame(camera, camera_index)
    show_preview(frame, "Live  |  Space to detect  |  Q to quit")
    frozen = False
    while True:
        key = preview_key(20 if frozen else 1)
        if key in QUIT_KEYS:
            return
        if key == ord(" "):
            frozen = not frozen
            if frozen:
                show_preview(frame, "Detecting...")
                if preview_key() in QUIT_KEYS:
                    return
                detections = detect_and_print(model, frame, roi)
                status = "Frozen" if detections else "No recognized shape"
                show_preview(
                    draw_detections(frame, detections),
                    f"{status}  |  Space to resume  |  Q to quit",
                )

        if not frozen:
            frame = read_frame(camera, camera_index)
            show_preview(frame, "Live  |  Space to detect  |  Q to quit")


def run_webcam(
    weights: Path,
    camera_index: int,
    roi: tuple[int, int, int, int] | None,
    *,
    headless: bool = False,
) -> None:
    print(f"Opening webcam {camera_index}...", file=sys.stderr, flush=True)
    camera = cv2.VideoCapture(camera_index)
    preview_opened = False
    try:
        if not camera.isOpened():
            raise OSError(f"Could not open webcam {camera_index}.")

        frame = read_frame(camera, camera_index)
        height, width = frame.shape[:2]
        print(
            f"Webcam {camera_index} active at {width}x{height}. Loading FastSAM...",
            file=sys.stderr, flush=True,
        )
        if not headless:
            show_preview(frame, "Loading FastSAM...")
            preview_opened = True
            if preview_key() in QUIT_KEYS:
                return

        model = load_model(weights)
        if preview_opened:
            if preview_key() not in QUIT_KEYS:
                run_preview(camera, camera_index, model, roi)
            return

        print("Detecting shapes. Press Ctrl+C to stop.", file=sys.stderr, flush=True)
        while True:
            detect_and_print(model, frame, roi)
            frame = read_frame(camera, camera_index)
    finally:
        camera.release()
        if preview_opened:
            cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--weights", type=Path,
        default=Path(__file__).resolve().parent.parent / "FastSAM-s.pt",
        help="Path to local pretrained FastSAM weights.",
    )
    parser.add_argument("--camera", type=int, default=0, help="Webcam index (default: 0).")
    parser.add_argument(
        "--roi", type=int, nargs=4, metavar=("X", "Y", "WIDTH", "HEIGHT"),
        help="Tabletop crop in camera pixels (default: the whole frame).",
    )
    parser.add_argument("--headless", action="store_true", help="Detect continuously without a preview.")
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error(f"Local weights not found: {args.weights}")

    try:
        roi = tuple(args.roi) if args.roi is not None else None
        run_webcam(args.weights, args.camera, roi, headless=args.headless)
    except KeyboardInterrupt:
        return
    except (ImportError, OSError, ValueError, cv2.error) as error:
        parser.exit(1, f"Error: {error}\n")


if __name__ == "__main__":
    main()
