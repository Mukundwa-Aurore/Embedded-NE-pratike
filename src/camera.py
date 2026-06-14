import os
import sys
from typing import List, Optional, Tuple

import cv2
import numpy as np


def _preferred_index(default: int = 0) -> int:
    raw = os.environ.get("FACELOCKING_CAMERA_INDEX", "").strip()
    if not raw:
        return default
    try:
        return int(raw)
    except ValueError:
        return default


def _backends() -> Tuple[int, ...]:
    if sys.platform == "win32":
        return (cv2.CAP_DSHOW, cv2.CAP_MSMF)
    return (0,)


def _frame_score(frame: np.ndarray) -> float:
    """Prefer cameras that return a real, non-black image."""
    if frame is None or frame.size == 0:
        return -1.0
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    brightness = float(np.mean(gray))
    if brightness < 2.0:
        return -1.0
    h, w = gray.shape[:2]
    return brightness + min(w, h) * 0.01


def probe_cameras(max_probe: int = 6) -> List[int]:
    """Return camera indices that can deliver a usable frame."""
    working: List[int] = []
    for idx in range(max_probe):
        if _try_open_index(idx) is not None:
            working.append(idx)
    return working


def _try_open_index(index: int) -> Optional[Tuple[cv2.VideoCapture, float]]:
    for backend in _backends():
        cap = cv2.VideoCapture(index, backend)
        if not cap.isOpened():
            cap.release()
            continue
        ok, frame = cap.read()
        if not ok:
            cap.release()
            continue
        score = _frame_score(frame)
        if score < 0:
            cap.release()
            continue
        return cap, score
    return None


def open_camera(
    preferred_index: int | None = None,
    max_probe: int = 6,
) -> cv2.VideoCapture:
    """Open the physical webcam (defaults to index 0 on Windows).

    Tries ``preferred_index`` first, then other indices. On Windows, uses
    DirectShow first, then Media Foundation. Skips devices that open but
    return black/empty frames (common with some virtual cameras).
    """
    if preferred_index is None:
        preferred_index = _preferred_index(0)

    preferred = _try_open_index(preferred_index)
    if preferred is not None:
        cap, _score = preferred
        print(f"[Camera] Using physical camera index {preferred_index}")
        return cap

    indices = [i for i in range(max_probe) if i != preferred_index]
    best_cap: Optional[cv2.VideoCapture] = None
    best_score = -1.0
    best_index = -1

    for idx in indices:
        opened = _try_open_index(idx)
        if opened is None:
            continue
        cap, score = opened
        if score > best_score:
            if best_cap is not None:
                best_cap.release()
            best_cap = cap
            best_score = score
            best_index = idx
        else:
            cap.release()

    if best_cap is None:
        tried = [preferred_index] + indices
        raise RuntimeError(
            f"Failed to open a physical camera (tried indices {tried}). "
            "Check Windows Settings > Privacy > Camera, close other apps using "
            "the webcam, or set FACELOCKING_CAMERA_INDEX (0 is usually the "
            "built-in/USB camera)."
        )

    print(f"[Camera] Using physical camera index {best_index}")
    return best_cap


def configure_capture(
    cap: cv2.VideoCapture,
    width: int = 1280,
    height: int = 720,
) -> Tuple[int, int]:
    """Apply common settings for a live USB/built-in webcam."""
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    return actual_width, actual_height


def main():
    print("Probing cameras...")
    found = probe_cameras()
    if found:
        print(f"Working camera indices: {found}")
    else:
        print("No working cameras found.")
        return

    cap = open_camera()
    print("Camera test. Press 'q' to quit.")

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Failed to read frame.")
            break

        cv2.imshow("Camera Test", frame)
        if (cv2.waitKey(1) & 0xFF) == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
