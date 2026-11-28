"""Write the printable board set (A, B, C1-C4; one A4 landscape page each) from the OpenCV board definitions.

Every pixel comes from ``cv2.aruco.CharucoBoard.generateImage`` (via ``arm_calib.boards.page_image``), plus a
caption and a 100 mm scale bar drawn with OpenCV. No other assets are used.

    uv run python scripts/make_boards_pdf.py [--out docs/boards/arm_calib_boards.pdf]
    uv run python scripts/check_pdf.py docs/boards/arm_calib_boards.pdf     # verify it

Print at 100 % ("actual size", no fit-to-page) on matte paper and check the 100 mm bar with a ruler.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from arm_calib.boards import A4_SHORT_M, BOARDS, page_image

PX_PER_MM = 16.0  # 406.4 dpi; every square size (12, 36, 28 mm) is a whole number of pixels


def page(name: str) -> np.ndarray:
    img, _, y0 = page_image(name, PX_PER_MM)
    s = BOARDS[name]
    _, h = s.size_m
    caption = (
        f"arm-calib board {name}: ChArUco {s.cols}x{s.rows}, square {s.square_m * 1000:g} mm, "
        f"marker {s.marker_m * 1000:g} mm, DICT_5X5_1000, ids {s.first_id}-{s.first_id + s.n_markers - 1}"
    )
    mm = PX_PER_MM
    top = int(y0 * 1000 * mm)  # top margin in px
    cv2.putText(img, caption, (int(10 * mm), int(top * 0.55)), cv2.FONT_HERSHEY_SIMPLEX, 1.6, 0, 3, cv2.LINE_AA)
    bottom = int((y0 + h) * 1000 * mm)
    y = bottom + int((A4_SHORT_M * 1000 * mm - bottom) * 0.5)
    x0 = int(10 * mm)
    cv2.rectangle(img, (x0, y - int(1 * mm)), (x0 + int(100 * mm) - 1, y + int(1 * mm)), 0, -1)
    for k in range(11):
        x = x0 + int(10 * k * mm) - (1 if k == 10 else 0)
        cv2.line(img, (x, y - int(2.5 * mm)), (x, y + int(2.5 * mm)), 0, 2)
    cv2.putText(
        img,
        "100 mm - print at 100 % (actual size, no scaling); check this bar with a ruler",
        (x0 + int(105 * mm), y + int(1.5 * mm)),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.3,
        0,
        2,
        cv2.LINE_AA,
    )
    return img


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path("docs/boards/arm_calib_boards.pdf"))
    args = ap.parse_args()
    pages = [Image.fromarray(page(n)).convert("1", dither=Image.Dither.NONE) for n in BOARDS]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    dpi = PX_PER_MM * 25.4
    pages[0].save(args.out, save_all=True, append_images=pages[1:], resolution=dpi)
    print(f"wrote {args.out}: {len(pages)} pages ({', '.join(BOARDS)}), {dpi:g} dpi, {args.out.stat().st_size} bytes")


if __name__ == "__main__":
    main()
