"""Board registry. Every printed board is an OpenCV ``cv2.aruco.CharucoBoard`` built from these numbers.

Board frame (OpenCV convention): origin at the top-left outer corner of the chessboard as drawn by
``CharucoBoard.generateImage``, x to the right, y down the printed image, z into the paper. Units: metres.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cache

import cv2
import numpy as np

DICT = cv2.aruco.DICT_5X5_1000
A4_LONG_M = 0.297
A4_SHORT_M = 0.210


@dataclass(frozen=True)
class BoardSpec:
    name: str
    cols: int  # squares along x (image width)
    rows: int  # squares along y (image height)
    square_m: float
    marker_m: float
    first_id: int

    @property
    def n_markers(self) -> int:
        return (self.cols * self.rows) // 2

    @property
    def size_m(self) -> tuple[float, float]:
        return self.cols * self.square_m, self.rows * self.square_m

    @property
    def ids(self) -> range:
        return range(self.first_id, self.first_id + self.n_markers)


BOARDS: dict[str, BoardSpec] = {
    "A": BoardSpec("A", 20, 14, 0.012, 0.009, 0),
    "B": BoardSpec("B", 7, 5, 0.036, 0.027, 200),
    "C1": BoardSpec("C1", 9, 6, 0.028, 0.021, 300),
    "C2": BoardSpec("C2", 9, 6, 0.028, 0.021, 330),
    "C3": BoardSpec("C3", 9, 6, 0.028, 0.021, 360),
    "C4": BoardSpec("C4", 9, 6, 0.028, 0.021, 390),
}


@cache
def dictionary() -> cv2.aruco.Dictionary:
    return cv2.aruco.getPredefinedDictionary(DICT)


@cache
def cv_board(name: str, legacy: bool = False) -> cv2.aruco.CharucoBoard:
    s = BOARDS[name]
    ids = np.arange(s.first_id, s.first_id + s.n_markers, dtype=np.int32)
    b = cv2.aruco.CharucoBoard((s.cols, s.rows), s.square_m, s.marker_m, dictionary(), ids)
    b.setLegacyPattern(legacy)
    return b


def corners_3d(name: str) -> np.ndarray:
    """(N, 3) ChArUco inner-corner positions in the board frame, metres. Index = ChArUco corner id."""
    return np.asarray(cv_board(name).getChessboardCorners(), dtype=np.float64).reshape(-1, 3)


def page_image(name: str, px_per_mm: float) -> tuple[np.ndarray, float, float]:
    """Render the board centred on an A4 landscape page.

    Returns (grey uint8 image, x offset, y offset) where the offsets (metres) locate the board-frame origin
    from the page's top-left corner. Square size is an integer number of pixels so the pattern edges are exact.
    """
    s = BOARDS[name]
    sq_px = round(s.square_m * 1000 * px_per_mm)
    if abs(sq_px - s.square_m * 1000 * px_per_mm) > 1e-6:
        raise ValueError("choose px_per_mm so a square is a whole number of pixels")
    bw, bh = s.cols * sq_px, s.rows * sq_px
    img = cv_board(name).generateImage((bw, bh), marginSize=0, borderBits=1)
    pw, ph = round(A4_LONG_M * 1000 * px_per_mm), round(A4_SHORT_M * 1000 * px_per_mm)
    page = np.full((ph, pw), 255, np.uint8)
    x0, y0 = (pw - bw) // 2, (ph - bh) // 2
    page[y0 : y0 + bh, x0 : x0 + bw] = img
    m_per_px = 1.0 / (px_per_mm * 1000)
    return page, x0 * m_per_px, y0 * m_per_px
