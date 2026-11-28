"""Calibration pipeline: ChArUco detections + measured joints -> intrinsics, hand-eye (camera in link5), board poses.

Stages
  1. calibrateCamera on every (frame, board) view, with iterative corner outlier rejection (corners next to the
     gripper or a shadow edge can be misplaced by several pixels).
  2. calibrateHandEye (Tsai, Park, Horaud, Andreff, Daniilidis) on the board seen in the most frames, robot poses
     from FK of the measured joints. The method whose result places that board most consistently in the world
     (smallest scatter of board corners over all frames) initialises stage 3. No ground truth is used.
  3. Bundle adjustment over intrinsics, distortion, hand-eye, every board pose, and (optionally) a per-frame joint
     correction with a Gaussian prior at the encoder noise. Robust (Huber) loss.

Everything is in metres and radians. Frames: world = roarm_mcp table frame (z up, table z = 0).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.optimize._numdiff import approx_derivative, group_columns
from scipy.sparse import lil_matrix

from .boards import corners_3d
from .detect import BoardDetection, detect
from .geometry import (
    Kinematics,
    T_from_vec,
    fk_link5,
    inv,
    rodrigues,
    rt,
    rvec,
    undistort_exact,
    vec_from_T,
)

HAND_EYE_METHODS = {
    "tsai": cv2.CALIB_HAND_EYE_TSAI,
    "park": cv2.CALIB_HAND_EYE_PARK,
    "horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
    "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


@dataclass
class Frame:
    q: np.ndarray  # measured joints (>= 5), rad
    detections: list[BoardDetection]


@dataclass
class Calibration:
    K: np.ndarray
    dist: np.ndarray
    T_l5_cam: np.ndarray
    boards: dict[str, np.ndarray]  # T_world_board
    stage: str
    info: dict = field(default_factory=dict)
    # Estimated joint zero offsets (true angle = reading + offset), rad. Zero unless --estimate-joint-offsets.
    joint_offset: np.ndarray = field(default_factory=lambda: np.zeros(5))
    # Estimated link-position errors (Kinematics.link_dpos), m. Zero unless --estimate-link-lengths.
    link_dpos: np.ndarray = field(default_factory=lambda: np.zeros((6, 3)))

    def kinematics(self) -> Kinematics:
        return Kinematics(np.asarray(self.joint_offset, np.float64), np.asarray(self.link_dpos, np.float64))

    def fk(self, q: np.ndarray) -> np.ndarray:
        """World -> link5 from joint readings, with this calibration's joint offsets and link errors."""
        return fk_link5(np.asarray(q, np.float64)[:5], self.kinematics())

    @classmethod
    def from_json(cls, d: dict) -> Calibration:
        i = d["intrinsics"]
        K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]])
        return cls(
            K,
            np.asarray(d["dist_k1_k2_p1_p2_k3"], np.float64),
            np.asarray(d["T_link5_camera"], np.float64),
            {k: np.asarray(v, np.float64) for k, v in d["T_world_board"].items()},
            d.get("stage", "?"),
            joint_offset=np.asarray(d.get("joint_zero_offset_rad", [0.0] * 5), np.float64),
            link_dpos=np.asarray(d.get("link_dpos_m", np.zeros((6, 3))), np.float64),
        )

    def to_json(self) -> dict:
        R = self.T_l5_cam[:3, :3]
        return {
            "stage": self.stage,
            "intrinsics": {"fx": self.K[0, 0], "fy": self.K[1, 1], "cx": self.K[0, 2], "cy": self.K[1, 2]},
            "dist_k1_k2_p1_p2_k3": self.dist.ravel().tolist(),
            "T_link5_camera": self.T_l5_cam.tolist(),
            "camera_in_link5": {
                "t_mm": (self.T_l5_cam[:3, 3] * 1000).tolist(),
                "rvec_rad": rvec(R).tolist(),
                "image_upside_down": bool(image_upside_down(self.T_l5_cam)),
            },
            "T_world_board": {k: v.tolist() for k, v in self.boards.items()},
            "joint_zero_offset_rad": np.asarray(self.joint_offset, float).tolist(),
            "joint_zero_offset_deg": np.degrees(np.asarray(self.joint_offset, float)).round(4).tolist(),
            "link_dpos_m": np.asarray(self.link_dpos, float).tolist(),
            "info": {k: v for k, v in self.info.items() if k != "dq"},
        }


def image_upside_down(T_l5_cam: np.ndarray) -> bool:
    """True if image 'down' (camera +y) points to link5 -y, i.e. away from the jaw: the picture is upside down
    relative to a camera whose image bottom is towards the gripper jaw."""
    return bool(T_l5_cam[:3, 1] @ np.array([0, 1.0, 0]) < 0)


# ------------------------------------------------------------------------------------------- stage 1: intrinsics
def _usable(d: BoardDetection, min_corners: int) -> bool:
    """Enough corners, not all on one line, and a well-conditioned board->image homography (OpenCV's intrinsics
    initialisation asserts on degenerate views)."""
    if len(d.ids) < min_corners:
        return False
    obj = corners_3d(d.board)[d.ids][:, :2]
    sv = np.linalg.svd(obj - obj.mean(0), compute_uv=False)
    if sv[1] < 0.15 * sv[0]:
        return False
    H, _ = cv2.findHomography(obj, d.corners, 0)
    return H is not None and H.shape == (3, 3) and np.isfinite(H).all()


def _views(frames: list[Frame], min_corners: int) -> list[tuple[int, BoardDetection]]:
    return [(i, d) for i, f in enumerate(frames) for d in f.detections if _usable(d, min_corners)]


def calibrate_intrinsics(
    frames: list[Frame], size: tuple[int, int], min_corners: int = 8, reject_px: float = 2.0, rounds: int = 3
) -> tuple[np.ndarray, np.ndarray, list[tuple[int, BoardDetection, np.ndarray]], float]:
    """Returns K, dist, [(frame index, detection with outliers removed, T_cam_board)], rms px."""
    views = _views(frames, min_corners)
    if len(views) < 3:
        raise ValueError(f"only {len(views)} usable board views (need >= 3 with >= {min_corners} corners)")
    masks = [np.ones(len(d.ids), bool) for _, d in views]
    K = dist = None
    rms = math.nan
    for r in range(rounds):
        keep = [
            k
            for k, m in enumerate(masks)
            if _usable(BoardDetection(views[k][1].board, views[k][1].ids[m], views[k][1].corners[m]), min_corners)
        ]
        objs = [corners_3d(views[k][1].board)[views[k][1].ids[masks[k]]].astype(np.float32) for k in keep]
        imgs = [views[k][1].corners[masks[k]].astype(np.float32) for k in keep]
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, size, None, None)
        if r == rounds - 1:
            break
        for j, k in enumerate(keep):
            d = views[k][1]
            proj, _ = cv2.projectPoints(corners_3d(d.board)[d.ids], rvecs[j], tvecs[j], K, dist)
            e = np.linalg.norm(proj.reshape(-1, 2) - d.corners, axis=1)
            masks[k] = e < max(reject_px, 4 * 1.4826 * np.median(e))
    out = []
    for j, k in enumerate(keep):
        i, d = views[k]
        m = masks[k]
        out.append((i, BoardDetection(d.board, d.ids[m], d.corners[m]), rt(rodrigues(rvecs[j]), tvecs[j])))
    return K, dist.ravel(), out, float(rms)


# -------------------------------------------------------------------------------------------- stage 2: hand-eye
def board_scatter_mm(T_wb_list: list[np.ndarray], board: str) -> float:
    """RMS distance of board corners from their mean position over views, in mm."""
    P = corners_3d(board)
    pts = np.stack([(T[:3, :3] @ P.T).T + T[:3, 3] for T in T_wb_list])
    return float(np.sqrt(np.mean(np.sum((pts - pts.mean(0)) ** 2, -1))) * 1000)


def mean_pose(Ts: list[np.ndarray]) -> np.ndarray:
    R = sum(T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(R)
    Rm = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return rt(Rm, np.mean([T[:3, 3] for T in Ts], 0))


def hand_eye_all(
    frames: list[Frame], views: list[tuple[int, BoardDetection, np.ndarray]], board: str
) -> dict[str, dict]:
    sel = [(i, T) for i, d, T in views if d.board == board]
    R_g2b = [fk_link5(frames[i].q)[:3, :3] for i, _ in sel]
    t_g2b = [fk_link5(frames[i].q)[:3, 3] for i, _ in sel]
    R_t2c = [T[:3, :3] for _, T in sel]
    t_t2c = [T[:3, 3] for _, T in sel]
    out = {}
    for name, flag in HAND_EYE_METHODS.items():
        try:
            R, t = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=flag)
        except cv2.error as e:  # pragma: no cover - reported, not hidden
            out[name] = {"error": str(e)}
            continue
        X = rt(R, t)
        T_wb = [fk_link5(frames[i].q) @ X @ T for i, T in sel]
        out[name] = {"T_l5_cam": X, "scatter_mm": board_scatter_mm(T_wb, board), "T_wb": mean_pose(T_wb)}
    return out


# ------------------------------------------------------------------------------------------ stage 3: bundle adj.
def bundle_adjust(
    frames: list[Frame],
    views: list[tuple[int, BoardDetection, np.ndarray]],
    K: np.ndarray,
    dist: np.ndarray,
    X: np.ndarray,
    boards: dict[str, np.ndarray],
    refine_intrinsics: bool = True,
    joint_sigma_rad: float | None = math.radians(0.4),
    pixel_sigma: float = 0.5,
    reject_sigma: float = 6.0,
    dq0: list | None = None,
    offset_joints: tuple[int, ...] = (),
    offset_sigma_rad: float | None = None,
    off0: np.ndarray | None = None,
    link_params: tuple[tuple[int, int], ...] = (),
    link0: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, np.ndarray], dict]:
    """offset_joints: joints whose zero offset is estimated as one global parameter each (no prior unless
    offset_sigma_rad is given; the per-frame corrections' zero-mean prior separates them). The fitted offsets are
    returned in info['joint_offset_rad'] (5 values, 0 for the others).
    link_params: (body, axis) entries of Kinematics.link_dpos estimated as global parameters (no prior); returned in
    info['link_dpos_m'] (6 x 3)."""
    names = sorted(boards)
    offset_joints = tuple(offset_joints)
    n_off = len(offset_joints)
    fidx = sorted({i for i, _, _ in views})
    fpos = {f: k for k, f in enumerate(fidx)}
    n_int = 9 if refine_intrinsics else 0
    use_dq = joint_sigma_rad is not None and joint_sigma_rad > 0
    n_dq = 5 * len(fidx) if use_dq else 0
    o_X = n_int
    o_B = o_X + 6
    o_Q = o_B + 6 * len(names)
    o_D = o_Q + n_dq
    link_params = tuple(link_params)
    o_L = o_D + n_off
    n_par = o_L + len(link_params)
    obs = [(fpos[i], names.index(d.board), corners_3d(d.board)[d.ids], d.corners.copy()) for i, d, _ in views]
    masks = [np.ones(len(o[3]), bool) for o in obs]

    x0 = np.zeros(n_par)
    if refine_intrinsics:
        x0[:9] = [K[0, 0], K[1, 1], K[0, 2], K[1, 2], *np.ravel(dist)[:5]]
    x0[o_X : o_X + 6] = vec_from_T(X)
    for k, n in enumerate(names):
        x0[o_B + 6 * k : o_B + 6 * k + 6] = vec_from_T(boards[n])
    qs = [np.asarray(frames[f].q[:5], np.float64) for f in fidx]
    if use_dq and dq0 is not None:
        x0[o_Q:o_D] = np.asarray(dq0, np.float64).ravel()
    off_init = np.zeros(5) if off0 is None else np.asarray(off0, np.float64)
    x0[o_D:o_L] = off_init[list(offset_joints)]
    for k, (b, a) in enumerate(link_params):
        x0[o_L + k] = 0.0 if link0 is None else link0[b, a]
    # Explicit parameter scales (typical uncertainty): px for fx..cy, unitless for distortion, rad, m, rad.
    xs = np.zeros(n_par)
    if refine_intrinsics:
        xs[:9] = [1.0, 1.0, 1.0, 1.0, 1e-3, 1e-3, 1e-4, 1e-4, 1e-3]
    xs[o_X:o_Q] = np.tile([1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3], 1 + len(names))
    xs[o_Q:] = 1e-3

    def unpack(x: np.ndarray):
        if refine_intrinsics:
            Kx = np.array([[x[0], 0, x[2]], [0, x[1], x[3]], [0, 0, 1.0]])
            dx = x[4:9]
        else:
            Kx, dx = K, np.ravel(dist)[:5]
        Xx = T_from_vec(x[o_X : o_X + 6])
        Bx = [T_from_vec(x[o_B + 6 * k : o_B + 6 * k + 6]) for k in range(len(names))]
        dq = x[o_Q:o_D].reshape(-1, 5) if use_dq else np.zeros((len(fidx), 5))
        off = np.zeros(5)
        off[list(offset_joints)] = x[o_D:o_L]
        dpos = np.zeros((6, 3))
        for k, (b, a) in enumerate(link_params):
            dpos[b, a] = x[o_L + k]
        return Kx, dx, Xx, Bx, dq, off, dpos

    def residuals(x: np.ndarray) -> np.ndarray:
        Kx, dx, Xx, Bx, dq, off, dpos = unpack(x)
        cams = [inv(fk_link5(qs[k] + dq[k], Kinematics(off, dpos)) @ Xx) for k in range(len(fidx))]
        res = []
        for (k, b, P, uv), m in zip(obs, masks):
            T = cams[k] @ Bx[b]
            proj, _ = cv2.projectPoints(P[m], rvec(T[:3, :3]), T[:3, 3], Kx, dx)
            res.append(((proj.reshape(-1, 2) - uv[m]) / pixel_sigma).ravel())
        if use_dq:
            res.append(dq.ravel() / joint_sigma_rad)
        if n_off and offset_sigma_rad:
            res.append(x[o_D:o_L] / offset_sigma_rad)
        return np.concatenate(res)

    def sparsity():
        n_pri = n_off if offset_sigma_rad else 0
        n_res = sum(2 * int(m.sum()) for m in masks) + n_dq + n_pri
        S = lil_matrix((n_res, n_par), dtype=np.int8)
        r = 0
        for (k, b, _, _), m in zip(obs, masks):
            n = 2 * int(m.sum())
            S[r : r + n, :n_int] = 1
            S[r : r + n, o_X : o_X + 6] = 1
            S[r : r + n, o_B + 6 * b : o_B + 6 * b + 6] = 1
            if use_dq:
                S[r : r + n, o_Q + 5 * k : o_Q + 5 * k + 5] = 1
            S[r : r + n, o_D:] = 1
            r += n
        for j in range(n_dq + n_pri):
            S[r + j, o_Q + j] = 1
        return S

    x = x0
    info: dict = {}
    for rnd in range(2):
        S = sparsity().tocsc()
        groups = group_columns(S)

        # Finite differences use the sparsity (few function calls); the step is solved exactly on a dense Jacobian,
        # which converges much faster than scipy's iterative sparse solver here.
        def jac(xx: np.ndarray, *_: object) -> np.ndarray:
            return approx_derivative(residuals, xx, method="2-point", sparsity=(S, groups)).toarray()  # noqa: B023

        sol = least_squares(
            residuals,
            x,
            jac=jac,
            loss="huber",
            f_scale=3.0,
            x_scale=xs,
            method="trf",
            tr_solver="exact",
            max_nfev=100,
            xtol=1e-9,
            ftol=1e-9,
        )
        x = sol.x
        # Drop corners whose residual is far beyond the pixel noise, then re-solve once.
        Kx, dx, Xx, Bx, dq, off, dpos = unpack(x)
        cams = [inv(fk_link5(qs[k] + dq[k], Kinematics(off, dpos)) @ Xx) for k in range(len(fidx))]
        changed = 0
        all_e = []
        for j, (k, b, P, uv) in enumerate(obs):
            T = cams[k] @ Bx[b]
            proj, _ = cv2.projectPoints(P, rvec(T[:3, :3]), T[:3, 3], Kx, dx)
            e = np.linalg.norm(proj.reshape(-1, 2) - uv, axis=1)
            new = e < reject_sigma * pixel_sigma
            changed += int(np.sum(new != masks[j]))
            masks[j] = new
            all_e.append(e[new])
        info = {
            "rounds": rnd + 1,
            "cost": float(sol.cost),
            "nfev": int(sol.nfev),
            "reproj_rms_px": float(np.sqrt(np.mean(np.concatenate(all_e) ** 2))),
            "corners_used": int(sum(m.sum() for m in masks)),
            "joint_correction_rms_deg": float(np.degrees(np.sqrt(np.mean(dq**2)))) if use_dq else 0.0,
            "success": bool(sol.success),
            "message": str(sol.message),
            "dq": dq.round(7).tolist(),
            "joint_offset_rad": off.tolist(),
            "offset_joints": list(offset_joints),
            "link_dpos_m": dpos.tolist(),
            "link_params": [list(p) for p in link_params],
        }
        if changed == 0:
            break
    Kx, dx, Xx, Bx, _, _, _ = unpack(x)
    return Kx, np.asarray(dx, np.float64).copy(), Xx, dict(zip(names, Bx)), info


# ----------------------------------------------------------------------------------------------------- driver
# Joint zero offsets that eye-in-hand board views can separate from the other unknowns. The base offset turns the
# whole arm about the world z axis, which the free board poses absorb exactly; the wrist-roll offset turns the camera
# about the roll axis, which the hand-eye absorbs exactly. Both are harmless for grasping as long as perception and
# motion use the same readings (see README), so they are not estimated.
OBSERVABLE_OFFSET_JOINTS = (1, 2, 3)
# Link-position errors (Kinematics.link_dpos[body, axis], parent frame): base height and x/y/z of link2..link5.
LINK_PARAM_NAMES: tuple[tuple[int, int], ...] = ((0, 2),) + tuple((b, a) for b in (2, 3, 4, 5) for a in range(3))
IDENTIFIABLE_LINK_PARAMS: tuple[tuple[int, int], ...] = ((2, 0), (2, 1), (3, 0), (4, 1), (5, 0))


def calibrate(
    frames: list[Frame],
    size: tuple[int, int],
    joint_sigma_deg: float = 0.4,
    pixel_sigma: float = 0.5,
    init_method: str | None = None,
    estimate_offsets: tuple[int, ...] = (),
    estimate_links: tuple[tuple[int, int], ...] = (),
) -> dict[str, Calibration]:
    """Run all stages. Returns {stage name: Calibration}; 'ba' is the final answer.

    init_method: hand-eye method for the BA start; None = pick by board-scatter (no ground truth needed).
    estimate_offsets: joints (0-based) whose zero offset the BA stages estimate (optional step; () = off, the
    default; OBSERVABLE_OFFSET_JOINTS = shoulder, elbow, wrist pitch).
    estimate_links: link-position errors (body, axis) estimated as well (optional; () = off, the default;
    IDENTIFIABLE_LINK_PARAMS = the structurally identifiable set, see scripts/kinematic_identifiability.py).
    """
    K, dist, views, rms = calibrate_intrinsics(frames, size)
    counts: dict[str, int] = {}
    for _, d, _ in views:
        counts[d.board] = counts.get(d.board, 0) + 1
    he_board = max(counts, key=lambda b: counts[b])
    he = hand_eye_all(frames, views, he_board)
    out: dict[str, Calibration] = {}
    for name, r in he.items():
        if "error" in r:
            continue
        X = r["T_l5_cam"]
        boards = {}
        for b in counts:
            Ts = [fk_link5(frames[i].q) @ X @ T for i, d, T in views if d.board == b]
            boards[b] = mean_pose(Ts)
        out[name] = Calibration(
            K,
            dist,
            X,
            boards,
            f"opencv_{name}",
            {"scatter_mm": r["scatter_mm"], "intrinsics_rms_px": rms, "hand_eye_board": he_board},
        )
    valid = [n for n in HAND_EYE_METHODS if n in out]
    pick = init_method or min(valid, key=lambda n: out[n].info["scatter_mm"])
    init = out[pick]
    jsig = math.radians(joint_sigma_deg) if joint_sigma_deg > 0 else None
    # BA without joint corrections (robot poses held rigid) and with them.
    common = {"init": pick, "views": counts}
    # Baseline: robot poses held rigid (no joint corrections). Shown to justify the joint corrections.
    Kb, db, Xb, Bb, info = bundle_adjust(
        frames, views, init.K, init.dist, init.T_l5_cam, init.boards, joint_sigma_rad=None, pixel_sigma=pixel_sigma
    )
    out["ba_rigid"] = Calibration(Kb, db, Xb, Bb, "ba_rigid", {**info, **common})
    # Stage 3a: intrinsics fixed at the vision-only estimate; hand-eye, boards and joint corrections free.
    oj = tuple(estimate_offsets)
    lp = tuple(estimate_links)
    Kb, db, Xb, Bb, info = bundle_adjust(
        frames,
        views,
        init.K,
        init.dist,
        init.T_l5_cam,
        init.boards,
        refine_intrinsics=False,
        joint_sigma_rad=jsig,
        pixel_sigma=pixel_sigma,
        offset_joints=oj,
        link_params=lp,
    )
    off_a = np.asarray(info["joint_offset_rad"])
    lnk_a = np.asarray(info["link_dpos_m"])
    out["ba_fixed_intr"] = Calibration(
        Kb, db, Xb, Bb, "ba_fixed_intr", {**info, **common}, joint_offset=off_a, link_dpos=lnk_a
    )
    # Stage 3b: release the intrinsics from the 3a solution. Accepted only if it keeps (almost) all corners and
    # does not raise the reprojection error; otherwise 3a is the answer.
    K2, d2, X2, B2, info2 = bundle_adjust(
        frames,
        views,
        Kb,
        db,
        Xb,
        Bb,
        refine_intrinsics=True,
        joint_sigma_rad=jsig,
        pixel_sigma=pixel_sigma,
        dq0=info["dq"],
        offset_joints=oj,
        off0=off_a,
        link_params=lp,
        link0=lnk_a,
    )
    ok = info2["corners_used"] >= 0.97 * info["corners_used"] and info2["reproj_rms_px"] <= 1.05 * info["reproj_rms_px"]
    if ok:
        out["ba"] = Calibration(
            K2,
            d2,
            X2,
            B2,
            "ba",
            {**info2, **common, "intrinsics_refined": True},
            joint_offset=np.asarray(info2["joint_offset_rad"]),
            link_dpos=np.asarray(info2["link_dpos_m"]),
        )
    else:
        out["ba"] = Calibration(
            Kb,
            db,
            Xb,
            Bb,
            "ba",
            {
                **info,
                **common,
                "intrinsics_refined": False,
                "rejected_refinement": {k: v for k, v in info2.items() if k != "dq"},
            },
            joint_offset=off_a,
            link_dpos=lnk_a,
        )
    return out


def backproject_to_plane(px: np.ndarray, q: np.ndarray, cal: Calibration, z_plane: float) -> np.ndarray:
    """Pixels -> 3D points on the horizontal plane z = z_plane (world), via FK(q) and the calibration."""
    return backproject_from_camera(px, cal.fk(q) @ cal.T_l5_cam, cal, z_plane)


def backproject_from_camera(px: np.ndarray, T_wc: np.ndarray, cal: Calibration, z_plane: float) -> np.ndarray:
    """Pixels -> 3D points on the plane z = z_plane (world), given the camera pose T_world_camera."""
    xy = undistort_exact(px, cal.K, cal.dist)
    rays_c = np.c_[xy, np.ones(len(xy))]
    o = T_wc[:3, 3]
    d = (T_wc[:3, :3] @ rays_c.T).T
    s = (z_plane - o[2]) / d[:, 2]
    return o + d * s[:, None]


# --------------------------------------------------------------------------------------------------------- CLI
def load_dataset(path: Path, pixel_noise: float = 0.0, seed: int = 0) -> tuple[list[Frame], tuple[int, int]]:
    meta = json.loads((path / "frames.json").read_text())
    rng = np.random.default_rng(seed)
    frames = []
    for f in meta["frames"]:
        img = cv2.imread(str(path / f["image"]), cv2.IMREAD_GRAYSCALE)
        dets = detect(img)
        for d in dets:
            d.corners = d.corners + rng.normal(0, pixel_noise, d.corners.shape) if pixel_noise else d.corners
        frames.append(Frame(np.asarray(f["joints_rad"], np.float64), dets))
    return frames, tuple(meta["image_size"])


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", type=Path, help="dir with frames.json (+ images); same layout for sim and hardware")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--joint-sigma-deg", type=float, default=0.4)
    ap.add_argument("--pixel-sigma", type=float, default=0.5)
    ap.add_argument(
        "--estimate-joint-offsets",
        action="store_true",
        help="optional: also estimate the shoulder, elbow and wrist-pitch zero offsets (evaluated with 40 poses)",
    )
    ap.add_argument(
        "--estimate-link-lengths",
        action="store_true",
        help="optional, experimental: also estimate the identifiable link-position errors (implies "
        "--estimate-joint-offsets; weakly determined at 0.4 deg joint noise, see TECH_REPORT.md)",
    )
    args = ap.parse_args()
    frames, size = load_dataset(args.dataset)
    res = calibrate(
        frames,
        size,
        args.joint_sigma_deg,
        args.pixel_sigma,
        estimate_offsets=OBSERVABLE_OFFSET_JOINTS
        if (args.estimate_joint_offsets or args.estimate_link_lengths)
        else (),
        estimate_links=IDENTIFIABLE_LINK_PARAMS if args.estimate_link_lengths else (),
    )
    out = {k: v.to_json() for k, v in res.items()}
    path = args.out or args.dataset / "calibration.json"
    path.write_text(json.dumps(out, indent=1, default=float))
    ba = res["ba"]
    print(
        json.dumps(
            {
                "final": ba.to_json()["intrinsics"],
                "camera_in_link5_mm": (ba.T_l5_cam[:3, 3] * 1000).round(1).tolist(),
                "upside_down": image_upside_down(ba.T_l5_cam),
                "info": ba.info,
                "hand_eye_scatter_mm": {
                    k: round(v.info["scatter_mm"], 2) for k, v in res.items() if "scatter_mm" in v.info
                },
            },
            indent=1,
            default=float,
        )
    )
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
