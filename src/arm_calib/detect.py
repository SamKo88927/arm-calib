"""ChArUco detection for all registered boards in one image."""

from __future__ import annotations

from dataclasses import dataclass
from functools import cache

import cv2
import numpy as np

from .boards import BOARDS, cv_board, dictionary


@dataclass
class BoardDetection:
    board: str
    ids: np.ndarray  # (N,) ChArUco corner ids
    corners: np.ndarray  # (N, 2) pixel coordinates, OpenCV convention (pixel centre = integer)


@cache
def _aruco_detector() -> cv2.aruco.ArucoDetector:
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE  # ChArUco corners are refined separately
    return cv2.aruco.ArucoDetector(dictionary(), p)


@cache
def _charuco_detector(name: str, legacy: bool) -> cv2.aruco.CharucoDetector:
    cp = cv2.aruco.CharucoParameters()
    cp.minMarkers = 1
    return cv2.aruco.CharucoDetector(cv_board(name, legacy), cp)


def detect(
    gray: np.ndarray, boards: tuple[str, ...] | None = None, min_corners: int = 6, legacy: bool = False
) -> list[BoardDetection]:
    """Detect markers once, then interpolate ChArUco corners per board. Boards with < min_corners are dropped."""
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_RGB2GRAY)
    m_corners, m_ids, _ = _aruco_detector().detectMarkers(gray)
    out: list[BoardDetection] = []
    if m_ids is None:
        return out
    m_ids = m_ids.ravel()
    for name in boards or tuple(BOARDS):
        s = BOARDS[name]
        sel = [i for i, mid in enumerate(m_ids) if s.first_id <= mid < s.first_id + s.n_markers]
        if not sel:
            continue
        mc = tuple(m_corners[i] for i in sel)
        mi = m_ids[sel].reshape(-1, 1).astype(np.int32)
        ch_corners, ch_ids, _, _ = _charuco_detector(name, legacy).detectBoard(gray, markerCorners=mc, markerIds=mi)
        if ch_ids is None or len(ch_ids) < min_corners:
            continue
        out.append(BoardDetection(name, ch_ids.ravel().astype(int), ch_corners.reshape(-1, 2).astype(np.float64)))
    return out
