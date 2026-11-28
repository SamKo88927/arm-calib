"""Grasp-time re-localisation (optional step, after calibration).

At the query / grasp pose the wrist camera usually sees a board whose world pose the calibration already measured
(board A in the grasp area; a C landmark if one is in view). Two ways to use it instead of trusting one noisy joint
reading:

  * ``camera_from_boards`` (PnP): camera pose in the world straight from the board corners, with the calibrated
    intrinsics and board poses. Uses no joint reading at all (the reading only picks between the two mirror
    solutions of a planar target). Tool pose = camera pose @ inv(hand-eye).
  * ``refine_joints`` (joint refinement): correct the five joint readings so that FK + hand-eye reproject the board
    corners, with a Gaussian prior at the expected joint noise. Same idea as the per-frame corrections in the BA.

The world frame is the calibration's world frame (the one the board poses were estimated in).

CLI, for a real photo taken at a grasp pose:
    uv run python -m arm_calib.relocalize out/sim_session/calibration.json photo.png --joints=b,s,e,t,r
prints the camera and tool pose from the board, and how far FK of the given joints is from it.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np
from roarm_mcp.model import TCP_OFFSET_M
from scipy.optimize import least_squares

from .boards import corners_3d
from .calibrate import Calibration
from .detect import BoardDetection, detect
from .geometry import inv, rodrigues, rot_angle_deg, rt, rvec, undistort_exact

TCP_IN_LINK5 = np.array([0.0, 0.0, TCP_OFFSET_M])
LM_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-12)


def board_correspondences(
    dets: list[BoardDetection], cal: Calibration, boards: tuple[str, ...] | None = None
) -> tuple[np.ndarray, np.ndarray]:
    """World points (N, 3) and pixels (N, 2) of every detected corner on a board the calibration knows."""
    obj, img = [], []
    for d in dets:
        if d.board not in cal.boards or (boards is not None and d.board not in boards):
            continue
        T = cal.boards[d.board]
        P = corners_3d(d.board)[d.ids]
        obj.append((T[:3, :3] @ P.T).T + T[:3, 3])
        img.append(d.corners)
    if not obj:
        return np.zeros((0, 3)), np.zeros((0, 2))
    return np.concatenate(obj), np.concatenate(img)


def _reproj(obj: np.ndarray, img: np.ndarray, rv: np.ndarray, tv: np.ndarray, cal: Calibration) -> np.ndarray:
    p, _ = cv2.projectPoints(obj, rv, tv, cal.K, cal.dist)
    return np.linalg.norm(p.reshape(-1, 2) - img, axis=1)


def _usable(obj: np.ndarray, min_corners: int) -> bool:
    if len(obj) < min_corners:
        return False
    sv = np.linalg.svd(obj - obj.mean(0), compute_uv=False)
    return bool(sv[1] > 0.15 * sv[0])  # not all on one line


def camera_from_boards(
    dets: list[BoardDetection],
    cal: Calibration,
    T_wc_guess: np.ndarray | None = None,
    boards: tuple[str, ...] | None = None,
    min_corners: int = 8,
    reject_px: float = 2.0,
) -> tuple[np.ndarray | None, dict]:
    """T_world_camera from the detected corners of known boards (PnP), or None if too few usable corners.

    Planar targets have a mirror ambiguity. Both a solve seeded from T_wc_guess (FK of the joint reading) and an
    unseeded SQPnP solve are tried; the lower reprojection error wins. Corner outliers (> max(reject_px, 4 MAD)) are
    dropped and the pose is refined once more.
    """
    obj, img = board_correspondences(dets, cal, boards)
    info: dict = {"n_corners": int(len(obj))}
    if not _usable(obj, min_corners):
        info["status"] = "too_few_corners"
        return None, info
    cands = []
    # OpenCV's own undistortion (inside solvePnP) diverges near the corners of strongly distorted images, so the
    # unseeded solve runs on exactly undistorted, normalised points.
    xy = undistort_exact(img, cal.K, cal.dist)
    ok, rv, tv, inl = cv2.solvePnPRansac(
        obj,
        xy.reshape(-1, 1, 2),
        np.eye(3),
        None,
        iterationsCount=200,
        reprojectionError=reject_px / cal.K[0, 0],
        flags=cv2.SOLVEPNP_SQPNP,
    )
    if ok:
        cands.append(("ransac", rv.ravel(), tv.ravel()))
    if T_wc_guess is not None:
        Tg = inv(T_wc_guess)
        ok, rv, tv = cv2.solvePnP(
            obj,
            img,
            cal.K,
            cal.dist,
            rvec(Tg[:3, :3]).reshape(3, 1).copy(),
            Tg[:3, 3].reshape(3, 1).copy(),
            useExtrinsicGuess=True,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if ok:
            cands.append(("seeded", rv.ravel(), tv.ravel()))
    if not cands:
        info["status"] = "pnp_failed"
        return None, info
    refined = []
    for name, rv, tv in cands:
        rv, tv = cv2.solvePnPRefineLM(
            obj, img, cal.K, cal.dist, rv.reshape(3, 1).copy(), tv.reshape(3, 1).copy(), criteria=LM_CRITERIA
        )
        refined.append((float(np.sqrt(np.mean(_reproj(obj, img, rv, tv, cal) ** 2))), name, rv, tv))
    refined.sort(key=lambda r: r[0])
    rms, name, rv, tv = refined[0]
    if len(refined) == 2:
        Ra, Rb = rodrigues(refined[0][2]), rodrigues(refined[1][2])
        info["solutions_disagree_deg"] = rot_angle_deg(Ra.T @ Rb)
    e = _reproj(obj, img, rv, tv, cal)
    keep = e < max(reject_px, 4 * 1.4826 * np.median(e))
    if keep.sum() < len(keep) and _usable(obj[keep], min_corners):
        rv, tv = cv2.solvePnPRefineLM(obj[keep], img[keep], cal.K, cal.dist, rv, tv, criteria=LM_CRITERIA)
        rms = float(np.sqrt(np.mean(_reproj(obj[keep], img[keep], rv, tv, cal) ** 2)))
    else:
        keep = np.ones(len(obj), bool)
    info.update({"status": "ok", "picked": name, "rms_px": rms, "n_used": int(keep.sum())})
    return inv(rt(rodrigues(rv), tv)), info


def refine_joints(
    q_meas: np.ndarray,
    dets: list[BoardDetection],
    cal: Calibration,
    joint_sigma_rad: float,
    pixel_sigma: float = 0.5,
    boards: tuple[str, ...] | None = None,
    min_corners: int = 8,
    reject_px: float = 3.0,
) -> tuple[np.ndarray | None, dict]:
    """Joint readings corrected so that FK + hand-eye reproject the visible board corners (Gaussian prior
    joint_sigma_rad per joint). Returns (q, info) or (None, info) without enough corners."""
    obj, img = board_correspondences(dets, cal, boards)
    info: dict = {"n_corners": int(len(obj))}
    if not _usable(obj, min_corners):
        info["status"] = "too_few_corners"
        return None, info
    q0 = np.asarray(q_meas, np.float64)[:5]
    keep = np.ones(len(obj), bool)

    def res(dq: np.ndarray) -> np.ndarray:
        T = inv(cal.fk(q0 + dq) @ cal.T_l5_cam)
        p, _ = cv2.projectPoints(obj[keep], rvec(T[:3, :3]), T[:3, 3], cal.K, cal.dist)
        return np.concatenate([((p.reshape(-1, 2) - img[keep]) / pixel_sigma).ravel(), dq / joint_sigma_rad])

    dq = np.zeros(5)
    for _ in range(2):
        dq = least_squares(res, dq, loss="huber", f_scale=3.0, x_scale=1e-3, xtol=1e-12, ftol=1e-12).x
        T = inv(cal.fk(q0 + dq) @ cal.T_l5_cam)
        e = _reproj(obj, img, rvec(T[:3, :3]), T[:3, 3], cal)
        new = e < max(reject_px, 4 * 1.4826 * np.median(e))
        if np.array_equal(new, keep) or not _usable(obj[new], min_corners):
            break
        keep = new
    info.update(
        {
            "status": "ok",
            "n_used": int(keep.sum()),
            "dq_deg": np.degrees(dq).tolist(),
            "rms_px": float(np.sqrt(np.mean(e[keep] ** 2))),
        }
    )
    return q0 + dq, info


def tool_pose(T_wc: np.ndarray, cal: Calibration) -> np.ndarray:
    """T_world_link5 from a camera pose and the hand-eye."""
    return T_wc @ inv(cal.T_l5_cam)


def tcp_position(T_w_l5: np.ndarray) -> np.ndarray:
    return T_w_l5[:3, :3] @ TCP_IN_LINK5 + T_w_l5[:3, 3]


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("calibration", type=Path, help="calibration.json written by arm_calib.calibrate")
    ap.add_argument("image", type=Path)
    ap.add_argument(
        "--joints",
        default=None,
        metavar="b,s,e,t,r",
        help="comma-separated joint readings (rad) at the photo, same order as frames.json",
    )
    ap.add_argument("--stage", default="ba")
    ap.add_argument("--joint-sigma-deg", type=float, default=0.4)
    args = ap.parse_args()
    cal = Calibration.from_json(json.loads(args.calibration.read_text())[args.stage])
    img = cv2.imread(str(args.image), cv2.IMREAD_GRAYSCALE)
    dets = detect(img)
    q = np.array([float(v) for v in args.joints.split(",")][:5]) if args.joints is not None else None
    guess = cal.fk(q) @ cal.T_l5_cam if q is not None else None
    T_wc, info = camera_from_boards(dets, cal, guess)
    out: dict = {"detections": {d.board: len(d.ids) for d in dets}, "pnp": info}
    if T_wc is not None:
        T_wl5 = tool_pose(T_wc, cal)
        out["camera_position_mm"] = (T_wc[:3, 3] * 1000).round(2).tolist()
        out["tcp_position_mm"] = (tcp_position(T_wl5) * 1000).round(2).tolist()
        out["T_world_camera"] = T_wc.round(6).tolist()
        if guess is not None:
            out["fk_minus_board_camera_mm"] = ((guess[:3, 3] - T_wc[:3, 3]) * 1000).round(2).tolist()
            out["fk_vs_board_camera_rot_deg"] = round(rot_angle_deg(guess[:3, :3].T @ T_wc[:3, :3]), 3)
            out["fk_minus_board_tcp_mm"] = ((tcp_position(cal.fk(q)) - tcp_position(T_wl5)) * 1000).round(2).tolist()
    if q is not None:
        qr, rinfo = refine_joints(q, dets, cal, math.radians(args.joint_sigma_deg))
        out["joint_refinement"] = rinfo
    print(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
