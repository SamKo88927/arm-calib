"""Check the printed PDF against the OpenCV board definitions (read-only on the PDF).

Rasterises each page with pdftoppm at 300 dpi into a temp dir, detects markers, and for every board reports:
detected marker ids, ChArUco corners found with the current and the legacy pattern, the homography residual of
marker corners vs. the board model, and the printed square size measured from the homography.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

from arm_calib.boards import BOARDS, cv_board
from arm_calib.detect import _aruco_detector, detect

DPI = 300
PDF = Path("docs/boards/arm_calib_boards.pdf")  # written by scripts/make_boards_pdf.py


def main() -> None:
    pdf = Path(sys.argv[1]) if len(sys.argv) > 1 else PDF
    results = []
    with tempfile.TemporaryDirectory() as td:
        subprocess.run(["pdftoppm", "-r", str(DPI), "-gray", "-png", str(pdf), f"{td}/p"], check=True)
        for page in sorted(Path(td).glob("p-*.png")):
            g = cv2.imread(str(page), cv2.IMREAD_GRAYSCALE)
            mc, mi, _ = _aruco_detector().detectMarkers(g)
            ids = sorted(int(i) for i in mi.ravel()) if mi is not None else []
            row: dict = {
                "page": page.stem,
                "n_markers": len(ids),
                "id_min": min(ids, default=None),
                "id_max": max(ids, default=None),
            }
            for name, s in BOARDS.items():
                if not ids or not (s.first_id <= ids[0] and ids[-1] < s.first_id + s.n_markers):
                    continue
                row["board"] = name
                row["expected_ids"] = [s.first_id, s.first_id + s.n_markers - 1]
                row["expected_corners"] = (s.cols - 1) * (s.rows - 1)
                for legacy in (False, True):
                    d = detect(g, (name,), legacy=legacy)
                    row[f"corners_legacy_{legacy}"] = int(len(d[0].ids)) if d else 0
                # Marker-corner homography: board model (metres) -> page pixels.
                b = cv_board(name)
                bid = list(b.getIds().ravel())
                bobj = b.getObjPoints()
                obj = np.concatenate([np.asarray(bobj[bid.index(int(i))])[:, :2] for i in mi.ravel()])
                img = np.concatenate([c.reshape(-1, 2) for c in mc]).astype(np.float64)
                obj = obj.astype(np.float64)
                H, _ = cv2.findHomography(obj, img, 0)
                proj = cv2.perspectiveTransform(obj.reshape(-1, 1, 2), H).reshape(-1, 2)
                row["marker_homography_rms_px"] = round(float(np.sqrt(np.mean(np.sum((proj - img) ** 2, 1)))), 3)
                # Square size: distance between board-model points (0,0) and (cols*sq, 0) mapped through H.
                w = s.cols * s.square_m
                p = cv2.perspectiveTransform(np.array([[[0, 0]], [[w, 0]]], np.float64), H).reshape(-1, 2)
                mm_measured = np.linalg.norm(p[1] - p[0]) / DPI * 25.4
                row["board_width_mm_measured"] = round(float(mm_measured), 2)
                row["board_width_mm_spec"] = round(w * 1000, 2)
                # Pixel-exact comparison of the printed pattern against OpenCV's generateImage.
                px_mm = DPI / 25.4
                gen = b.generateImage(
                    (round(s.cols * s.square_m * 1000 * px_mm), round(s.rows * s.square_m * 1000 * px_mm)), marginSize=0
                )
                S = np.diag([1 / (px_mm * 1000), 1 / (px_mm * 1000), 1.0])
                warped = cv2.warpPerspective(g, np.linalg.inv(H @ S), (gen.shape[1], gen.shape[0]))
                row["pattern_pixel_agreement"] = round(float(np.mean((warped > 127) == (gen > 127))), 4)
            results.append(row)
    print(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
