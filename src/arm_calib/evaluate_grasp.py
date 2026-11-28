"""Grasp-time accuracy in simulation: re-localisation and systematic arm errors.

Two experiments, both scored on the held-out working poses (never on the capture-plan poses the calibration was fit
on), multi-worker like ``arm_calib.evaluate``:

``--experiment reloc``  (nominal arm; joint noise only)
    Per seed and joint noise sigma: calibrate on the 40-pose plan (capture noise sigma, 0.5 px), then at every
    held-out query pose render the real wrist-camera image, detect boards, and locate held-out table points
    (z = 0 and 30 mm, 0.5 px) with each method:
      fk1        FK of one noisy joint reading (the old 'e2e')
      avg4/16    FK of the mean of 4 / 16 readings, if ALL the noise is read-out jitter (sigma/sqrt(N) by construction)
      mixed16    half the variance is a per-visit positioning error, half is jitter; mean of 16 readings
      pnp_A      camera pose from board A by PnP (no joints used)
      fused_A    joint readings corrected against board A (prior = sigma)
      pnp_A_px1.5      as pnp_A with 1.5 px instead of 0.5 px corner noise
      pnp_A_occluded   an object hides every A corner within 60 mm of a point near the image centre
      pnp_A_patch      only a 72 x 72 mm patch of A is usable (a small landmark tag in the grasp area)
      calib      exact joints (calibration error only)
    plus a separate held-out set of C-landmark views (C boards are not visible from the working poses), scored on
    points in the plane of the visible C board within 100 mm of its centre: fk1_C, pnp_C, fused_C.
    Also the tool-centre-point (TCP) position error for each method.

``--experiment kin``  (systematic arm errors in the truth)
    Joint zero offsets uniform +-2 deg on all five joints and/or every link position +-1 mm per axis. Calibrated
    with the standard pipeline and with joint-offset estimation (shoulder, elbow, wrist pitch). The score is where
    the tool really lands: the target estimate is turned into a joint command by the calibrated model's IK (tool
    vertical, roll 0), and the true arm's FK gives the TCP. This metric is blind to the base and roll offsets that
    perception and motion share (gauge), as it should be. Offset recovery error is reported for joints 1-3.
"""

from __future__ import annotations

import copy
import json
import math
import multiprocessing as mp
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.optimize import least_squares

from .boards import corners_3d
from .calibrate import (
    IDENTIFIABLE_LINK_PARAMS,
    OBSERVABLE_OFFSET_JOINTS,
    Calibration,
    Frame,
    backproject_from_camera,
    calibrate,
)
from .detect import BoardDetection, detect
from .evaluate import PIXEL_NOISE, heldout_points
from .geometry import Kinematics, T_from_vec, fk_link5, inv, rvec
from .relocalize import TCP_IN_LINK5, camera_from_boards, refine_joints, tcp_position, tool_pose
from .scene import Truth, WristCamRenderer, random_kinematics, random_truth

RELOC_SIGMAS = (0.1, 0.2, 0.3, 0.5, 0.7)
KIN_SIGMAS = (0.0, 0.3)
KIN_SCENARIOS = ("nominal", "offsets", "links", "both")
# (name, offset joints, link parameters): std = current pipeline, est = + joint offsets, estl = + link lengths.
KIN_PIPES = (
    ("std", (), ()),
    ("est", OBSERVABLE_OFFSET_JOINTS, ()),
    ("estl", OBSERVABLE_OFFSET_JOINTS, IDENTIFIABLE_LINK_PARAMS),
)


# ------------------------------------------------------------------------------------------------- helpers
def render_detect(truth: Truth, qs: list, rng: np.random.Generator) -> list[list[BoardDetection]]:
    r = WristCamRenderer(truth)
    out = [detect(r.render(np.asarray(q), rng)) for q in qs]
    r.close()
    return out


def noisy(
    dets: list[BoardDetection], rng: np.random.Generator, px: float, boards: tuple[str, ...] | None = None
) -> list[BoardDetection]:
    return [
        BoardDetection(d.board, d.ids, d.corners + rng.normal(0, px, d.corners.shape))
        for d in dets
        if boards is None or d.board in boards
    ]


def keep_corners(dets: list[BoardDetection], truth: Truth, pred) -> list[BoardDetection]:
    """Keep only corners whose TRUE world position satisfies pred(world xyz (N,3), board-frame xyz (N,3))."""
    out = []
    for d in dets:
        P = corners_3d(d.board)[d.ids]
        T = truth.boards[d.board]
        m = pred((T[:3, :3] @ P.T).T + T[:3, 3], P)
        if m.sum() >= 1:
            out.append(BoardDetection(d.board, d.ids[m], d.corners[m]))
    return out


def plane_points(
    truth: Truth, q: np.ndarray, board: str, rng: np.random.Generator, half: float = 0.10, step: float = 0.01
) -> tuple[np.ndarray, np.ndarray]:
    """Held-out points in the plane of `board` within +-half of its centre that the camera sees, with noisy px."""
    T = truth.boards[board]
    centre = T[:3, 3] + T[:3, :3] @ np.r_[np.array(_board_size(board)) / 2, 0]
    g = np.arange(-half, half + 1e-9, step)
    gx, gy = np.meshgrid(g, g)
    P = np.c_[centre[0] + gx.ravel(), centre[1] + gy.ravel(), np.full(gx.size, centre[2])]
    T_cw = inv(fk_link5(q, truth.kin) @ truth.T_l5_cam)
    Pc = (T_cw[:3, :3] @ P.T).T + T_cw[:3, 3]
    front = Pc[:, 2] > 0.03
    px, _ = cv2.projectPoints(Pc[front], np.zeros(3), np.zeros(3), truth.K, truth.dist)
    px = px.reshape(-1, 2)
    ins = (px[:, 0] >= 0) & (px[:, 0] < truth.W) & (px[:, 1] >= 0) & (px[:, 1] < truth.H)
    return P[front][ins], px[ins] + rng.normal(0, PIXEL_NOISE, (int(ins.sum()), 2))


def _board_size(board: str) -> tuple[float, float]:
    from .boards import BOARDS

    return BOARDS[board].size_m


def calibrate_noisy(
    truth: Truth,
    plan_q: list,
    dets: list,
    sigma: float,
    seed_key: list[int],
    estimate_offsets: tuple[int, ...] = (),
    estimate_links: tuple[tuple[int, int], ...] = (),
) -> Calibration:
    crng = np.random.default_rng(seed_key)
    frames = [
        Frame(np.asarray(q) + crng.normal(0, math.radians(sigma), 5), noisy(ds, crng, PIXEL_NOISE))
        for q, ds in zip(plan_q, dets)
    ]
    return calibrate(
        frames,
        (truth.W, truth.H),
        joint_sigma_deg=0.4,
        pixel_sigma=PIXEL_NOISE,
        estimate_offsets=estimate_offsets,
        estimate_links=estimate_links,
    )["ba"]


def equivalent_kinematics(
    kin: Kinematics | None, T_l5_cam: np.ndarray, n_q: int = 60, seed: int = 0, gauge: dict | None = None
) -> tuple[np.ndarray, np.ndarray, float]:
    """The identifiable parameters (shoulder/elbow/pitch offsets, IDENTIFIABLE_LINK_PARAMS) that reproduce a true
    arm's camera poses exactly, up to the gauge (a rigid world transform, absorbed by the board poses, and a
    hand-eye change). This is what a perfect calibration can recover; recovery errors are measured against it.

    Returns (joint offsets (5,) with base/roll 0, link_dpos (6, 3) with only the identifiable entries, max camera
    position residual in m over n_q random arm configurations)."""
    rng = np.random.default_rng(seed)
    qs = rng.uniform([-1.2, -0.6, 0.6, -1.2, -3.0], [1.2, 0.9, 2.9, 1.5, 3.0], (n_q, 5))
    kin_t = kin or Kinematics()
    true_cams = [fk_link5(q, kin_t) @ T_l5_cam for q in qs]
    oj, lp = list(OBSERVABLE_OFFSET_JOINTS), list(IDENTIFIABLE_LINK_PARAMS)

    def unpack(x: np.ndarray) -> tuple[Kinematics, np.ndarray, np.ndarray]:
        off = np.zeros(5)
        off[oj] = x[:3]
        d = np.zeros((6, 3))
        for k, (b, a) in enumerate(lp):
            d[b, a] = x[3 + k]
        return Kinematics(off, d), T_from_vec(x[8:14]), T_from_vec(x[14:20])

    def res(x: np.ndarray) -> np.ndarray:
        km, W, X = unpack(x)
        out = []
        for q, Tt in zip(qs, true_cams, strict=True):
            T = W @ fk_link5(q, km) @ X
            out.append(np.r_[T[:3, 3] - Tt[:3, 3], 0.1 * rvec(T[:3, :3].T @ Tt[:3, :3])])
        return np.concatenate(out)

    x0 = np.r_[np.zeros(8), np.zeros(6), np.r_[rvec(T_l5_cam[:3, :3]), T_l5_cam[:3, 3]]]
    sol = least_squares(res, x0, method="lm", xtol=1e-15, ftol=1e-15, gtol=1e-15, max_nfev=2000)
    km, W, X = unpack(sol.x)
    worst = float(np.abs(sol.fun.reshape(-1, 6)[:, :3]).max())
    if gauge is not None:  # optional output: world transform (calibration world -> true world) and hand-eye
        gauge["W"], gauge["T_l5_cam"] = W, X
    return km.joint_offset, km.link_dpos, worst


# --------------------------------------------------------------------------- where the tool really lands (kin)
IK_START = np.array([0.634, 1.997, 0.512])  # shoulder, elbow, wrist pitch for a vertical tool near (0.22, 0, 0)
LATTICE = (
    np.arange(0.12, 0.321, 0.025),
    np.arange(-0.12, 0.121, 0.03),
    np.array([-0.02, 0.0, 0.015, 0.03, 0.045, 0.06]),
)


def ik_vertical(P: np.ndarray, model: Kinematics | np.ndarray | None = None) -> tuple[np.ndarray, float]:
    """Joint READINGS (roll 0) that put the model's TCP at P with the tool pointing straight down.
    model: the arm model used for the command (a calibration's Kinematics; a bare array = joint offsets only)."""
    if model is None:
        model = Kinematics()
    elif not isinstance(model, Kinematics):
        model = Kinematics(np.asarray(model, np.float64))
    joint_offset = model.joint_offset

    def r(x: np.ndarray) -> np.ndarray:
        T = fk_link5(np.r_[x, 0.0], model)
        return np.r_[T[:3, :3] @ TCP_IN_LINK5 + T[:3, 3] - P, 0.1 * (T[:3, 2] - [0, 0, -1])]

    best = None
    for start in (IK_START, IK_START + [-0.4, 0.6, 0.0], IK_START + [0.4, -0.6, 0.0], IK_START + [-0.8, 1.0, 0.0]):
        x0 = np.r_[math.atan2(P[1], P[0]) - joint_offset[0], start - joint_offset[1:4]]
        s = least_squares(r, x0, method="lm", xtol=1e-14, ftol=1e-14)
        e = float(np.abs(s.fun).max())
        if best is None or e < best[1]:
            best = (np.r_[s.x, 0.0], e)
        if e < 1e-9:
            break
    return best


def landing_bias(kin_true: Kinematics | None, cal: Calibration) -> RegularGridInterpolator | None:
    """b(P) = true TCP - P when the arm is commanded (via the calibrated model's IK) to put its TCP at P.
    None when model and truth are identical."""
    if (kin_true is None or kin_true.is_nominal()) and cal.kinematics().is_nominal():
        return None
    B = np.zeros(tuple(len(a) for a in LATTICE) + (3,))
    worst = 0.0
    for i, x in enumerate(LATTICE[0]):
        for j, y in enumerate(LATTICE[1]):
            for k, z in enumerate(LATTICE[2]):
                P = np.array([x, y, z])
                q, e = ik_vertical(P, cal.kinematics())
                worst = max(worst, e)
                B[i, j, k] = tcp_position(fk_link5(q, kin_true)) - P
    if worst > 1e-7:
        raise RuntimeError(f"IK did not converge on the lattice (residual {worst:.2e})")
    return RegularGridInterpolator(LATTICE, B, bounds_error=False, fill_value=None)


def landing_error_mm(P_est: np.ndarray, P_true: np.ndarray, bias: RegularGridInterpolator | None) -> np.ndarray:
    land = P_est if bias is None else P_est + bias(P_est)
    return 1000 * np.linalg.norm(land - P_true, axis=1)


# ------------------------------------------------------------------------------------------------- scoring
def _acc(store: dict, method: str, key: str, vals) -> None:
    store.setdefault(method, {}).setdefault(key, []).extend(
        np.round(np.atleast_1d(np.asarray(vals, float)), 4).tolist()
    )


def score_queries(
    truth: Truth,
    cal: Calibration,
    q_eval: list,
    eval_dets: list,
    held: list,
    sigma: float,
    rng: np.random.Generator,
    methods: tuple[str, ...],
    bias=None,
    board_set: tuple[str, ...] = ("A",),
    suffix: str = "",
    landing: bool = False,
    repeats: int = 1,
) -> dict:
    """held: [(pose index, plane z, true points, noisy px)]. Returns {method: {z0|z30|plane|tcp|land_*: [mm],
    fail: [0/1 per query]}}. repeats: independent joint-noise / corner-noise draws per query pose."""
    s = math.radians(sigma)
    out: dict = {}
    for k, q in [(k, q) for k, q in enumerate(q_eval) for _ in range(repeats)]:
        q = np.asarray(q)
        tcp_true = tcp_position(fk_link5(q, truth.kin))
        cam_true = fk_link5(q, truth.kin) @ truth.T_l5_cam
        reading = q + rng.normal(0, s, 5)
        jit = rng.normal(0, s, (16, 5))
        visit = rng.normal(0, s / math.sqrt(2), 5)
        cams: dict[str, np.ndarray | None] = {}
        tcps: dict[str, np.ndarray | None] = {}
        for m in methods:
            T_wc = None
            if m == "calib":
                T_wl5 = cal.fk(q)
            elif m == "fk1":
                T_wl5 = cal.fk(reading)
            elif m in ("avg4", "avg16"):
                n = int(m[3:])
                T_wl5 = cal.fk(q + jit[:n].mean(0))
            elif m == "mixed16":
                T_wl5 = cal.fk(q + visit + jit.mean(0) / math.sqrt(2))
            elif m.startswith("pnp") or m.startswith("fused"):
                dets = eval_dets[k]
                px = 1.5 if "px1.5" in m else PIXEL_NOISE
                dd = noisy(dets, rng, px, board_set)
                if "occluded" in m:
                    c = backproject_from_camera(
                        np.array([[truth.W / 2, truth.H / 2]]),
                        fk_link5(q, truth.kin) @ truth.T_l5_cam,
                        Calibration(truth.K, truth.dist, truth.T_l5_cam, {}, "t"),
                        0.0,
                    )[0]
                    c[:2] += rng.uniform(-0.03, 0.03, 2)
                    dd = keep_corners(dd, truth, lambda W, P, c=c: np.linalg.norm(W[:, :2] - c[:2], axis=1) > 0.06)
                if "patch" in m and dd:
                    d0 = max(dd, key=lambda d: len(d.ids))
                    cen = corners_3d(d0.board)[d0.ids][rng.integers(len(d0.ids))]
                    dd = keep_corners(
                        [d0], truth, lambda W, P, cen=cen: np.all(np.abs(P[:, :2] - cen[:2]) <= 0.036 + 1e-9, axis=1)
                    )
                if m.startswith("pnp"):
                    T_wc, _ = camera_from_boards(dd, cal, cal.fk(reading) @ cal.T_l5_cam)
                    T_wl5 = tool_pose(T_wc, cal) if T_wc is not None else None
                else:
                    qh, _ = refine_joints(reading, dd, cal, max(s, math.radians(0.05)), PIXEL_NOISE)
                    T_wl5 = cal.fk(qh) if qh is not None else None
            else:
                raise ValueError(m)
            if T_wl5 is not None and T_wc is None:
                T_wc = T_wl5 @ cal.T_l5_cam
            cams[m] = T_wc
            tcps[m] = None if T_wl5 is None else tcp_position(T_wl5)
        for m in methods:
            if cams[m] is None:
                _acc(out, m + suffix, "fail", 1)
                continue
            _acc(out, m + suffix, "fail", 0)
            _acc(out, m + suffix, "tcp", 1000 * np.linalg.norm(tcps[m] - tcp_true))
            for kk, h, P, px in held:
                if kk != k:
                    continue
                P_est = backproject_from_camera(px, cams[m], cal, h)
                key = f"z{round(h * 1000)}" if suffix == "" else "plane"
                _acc(out, m + suffix, key, 1000 * np.linalg.norm(P_est - P, axis=1))
                _acc(out, m + suffix, key + "_range", 1000 * np.linalg.norm(P - cam_true[:3, 3], axis=1))
                if landing:
                    _acc(out, m + suffix, "land_" + key, landing_error_mm(P_est, P, bias))
    return out


RELOC_METHODS = (
    "calib",
    "fk1",
    "avg4",
    "avg16",
    "mixed16",
    "pnp_A",
    "fused_A",
    "pnp_A_px1.5",
    "pnp_A_occluded",
    "pnp_A_patch",
)
C_METHODS = ("fk1", "pnp", "fused")


def run_seed_reloc(args) -> dict:
    seed, plan_q, eval_q, c_q, sigmas = args
    t0 = time.time()
    rng = np.random.default_rng(1000 + seed)
    truth = random_truth(rng)  # same truth as arm_calib.evaluate for this seed
    dets = render_detect(truth, plan_q, rng)
    eval_dets = render_detect(truth, eval_q, rng)
    c_dets = render_detect(truth, c_q, rng)
    hrng = np.random.default_rng([seed, 31])
    q_eval = [np.asarray(q) for q in eval_q]
    held = heldout_points(truth, q_eval, hrng)
    held_c, c_board = [], []
    for k, (q, ds) in enumerate(zip(c_q, c_dets)):
        cs = [d for d in ds if d.board.startswith("C")]
        if not cs:
            c_board.append(None)
            continue
        b = max(cs, key=lambda d: len(d.ids)).board
        c_board.append(b)
        P, px = plane_points(truth, np.asarray(q), b, hrng)
        if len(P):
            held_c.append((k, float(np.mean(P[:, 2])), P, px))
    vis = {
        "A_corners_eval": [sum(len(d.ids) for d in ds if d.board == "A") for ds in eval_dets],
        "C_corners_eval": [sum(len(d.ids) for d in ds if d.board.startswith("C")) for ds in eval_dets],
        "C_corners_cview": [sum(len(d.ids) for d in ds if d.board.startswith("C")) for ds in c_dets],
        "cview_board": c_board,
        "cview_cam_dist_mm": [
            float(1000 * np.linalg.norm((fk_link5(np.asarray(q)) @ truth.T_l5_cam)[:3, 3] - truth.boards[b][:3, 3]))
            if b
            else None
            for q, b in zip(c_q, c_board)
        ],
    }
    out = {"seed": seed, "visibility": vis, "sigmas": {}}
    for sig in sigmas:
        try:
            cal = calibrate_noisy(truth, plan_q, dets, sig, [seed, 40, int(round(sig * 100))])
        except Exception as e:  # recorded, never hidden
            out["sigmas"][str(sig)] = {"error": repr(e)}
            continue
        qrng = np.random.default_rng([seed, 7, int(round(sig * 100))])
        r = score_queries(truth, cal, q_eval, eval_dets, held, sig, qrng, RELOC_METHODS, repeats=3)
        rc = score_queries(
            truth,
            cal,
            [np.asarray(q) for q in c_q],
            c_dets,
            held_c,
            sig,
            qrng,
            C_METHODS,
            repeats=3,
            board_set=("C1", "C2", "C3", "C4"),
            suffix="_C",
        )
        out["sigmas"][str(sig)] = {**r, **rc}
    out["seconds"] = time.time() - t0
    return out


def run_seed_kin(args) -> dict:
    seed, plan_q, eval_q, sigmas, offset_deg, link_mm = args
    t0 = time.time()
    rng = np.random.default_rng(1000 + seed)
    base = random_truth(rng)
    kfull = random_kinematics(np.random.default_rng([seed, 2000]), offset_deg, link_mm)
    kins = {
        "nominal": None,
        "offsets": Kinematics(kfull.joint_offset.copy()),
        "links": Kinematics(link_dpos=kfull.link_dpos.copy()),
        "both": kfull,
    }
    q_eval = [np.asarray(q) for q in eval_q]
    out = {
        "seed": seed,
        "true_offset_deg": np.degrees(kfull.joint_offset).tolist(),
        "link_dpos_mm": (kfull.link_dpos * 1000).tolist(),
        "scenarios": {},
    }
    for scen, kin in kins.items():
        truth = copy.copy(base)
        truth.kin = kin
        rrng = np.random.default_rng([seed, 5])
        dets = render_detect(truth, plan_q, rrng)
        eval_dets = render_detect(truth, eval_q, rrng)
        held = heldout_points(truth, q_eval, np.random.default_rng([seed, 31]))
        eq_off, eq_links, eq_resid = equivalent_kinematics(kin, truth.T_l5_cam)
        out.setdefault("equivalent", {})[scen] = {
            "offset_deg": np.degrees(eq_off).tolist(),
            "link_dpos_mm": (eq_links * 1000).tolist(),
            "fit_residual_m": eq_resid,
        }
        for sig in sigmas:
            for pipe, oj, lp in KIN_PIPES:
                key = f"{scen}|{sig}|{pipe}"
                try:
                    cal = calibrate_noisy(truth, plan_q, dets, sig, [seed, 40, int(round(sig * 100))], oj, lp)
                except Exception as e:
                    out["scenarios"][key] = {"error": repr(e)}
                    continue
                bias = landing_bias(kin, cal)
                qrng = np.random.default_rng([seed, 7, int(round(sig * 100))])
                r = score_queries(
                    truth,
                    cal,
                    q_eval,
                    eval_dets,
                    held,
                    sig,
                    qrng,
                    ("calib", "fk1", "pnp_A"),
                    bias=bias,
                    repeats=3,
                    landing=True,
                )
                true_off = np.zeros(5) if kin is None else kin.joint_offset
                r["offset_err_deg"] = np.degrees(cal.joint_offset - true_off)[list(OBSERVABLE_OFFSET_JOINTS)].tolist()
                r["offset_est_deg"] = np.degrees(cal.joint_offset).tolist()
                # Against the identifiable equivalent of the truth (what a perfect calibration recovers).
                r["offset_err_equiv_deg"] = np.degrees(cal.joint_offset - eq_off)[
                    list(OBSERVABLE_OFFSET_JOINTS)
                ].tolist()
                if lp:
                    r["link_err_mm"] = [1000 * float(cal.link_dpos[b, a] - eq_links[b, a]) for b, a in lp]
                    r["link_est_mm"] = [1000 * float(cal.link_dpos[b, a]) for b, a in lp]
                r["reproj_rms_px"] = cal.info.get("reproj_rms_px")
                r["joint_correction_rms_deg"] = cal.info.get("joint_correction_rms_deg")
                out["scenarios"][key] = r
    out["seconds"] = time.time() - t0
    return out


def cview_poses(plan_q: list, seed: int = 4242, n: int = 10) -> list[np.ndarray]:
    """Held-out views of the C landmarks (a different sampling seed from the plan; checked not to be plan poses)."""
    from .plan import SafetyModel, nominal_truth, sample_candidates, select_diverse

    rng = np.random.default_rng(seed)
    c = sample_candidates(
        rng, 30000, SafetyModel(), nominal_truth(), {b: (16, 0.12, 0.45) for b in ("C1", "C2", "C3", "C4")}
    )
    qs = [x.q for x in select_diverse(c, n, rng)]
    P = np.asarray(plan_q)
    for q in qs:
        assert np.min(np.max(np.abs(P - q), axis=1)) > math.radians(2), "held-out C view coincides with a plan pose"
    return qs


def main() -> None:
    import argparse

    from .plan import eval_poses

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--experiment", choices=("reloc", "kin"), required=True)
    ap.add_argument("--plan", type=Path, default=Path("out/capture_plan.json"))
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=max(1, (mp.cpu_count() or 2) - 2))
    ap.add_argument("--offset-deg", type=float, default=2.0, help="kin: joint zero offsets uniform in +-this")
    ap.add_argument("--link-mm", type=float, default=1.0, help="kin: link position errors uniform in +-this per axis")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    plan = json.loads(args.plan.read_text())
    plan_q = [p["joints_rad"] for p in plan["poses"]]
    eval_q = [q.tolist() for q in eval_poses()]
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    if args.experiment == "reloc":
        c_q = [q.tolist() for q in cview_poses(plan_q)]
        jobs = [(s, plan_q, eval_q, c_q, RELOC_SIGMAS) for s in seeds]
        fn = run_seed_reloc
        meta = {"eval_poses": eval_q, "cview_poses": c_q, "sigmas": RELOC_SIGMAS}
    else:
        jobs = [(s, plan_q, eval_q, KIN_SIGMAS, args.offset_deg, args.link_mm) for s in seeds]
        fn = run_seed_kin
        meta = {"eval_poses": eval_q, "sigmas": KIN_SIGMAS, "offset_deg": args.offset_deg, "link_mm": args.link_mm}
    out_path = args.out or Path(f"out/grasp_{args.experiment}_raw.json")
    results = []
    with mp.get_context("spawn").Pool(args.workers) as pool:
        for res in pool.imap_unordered(fn, jobs):
            results.append(res)
            print(f"seed {res['seed']} done in {res['seconds']:.0f}s ({len(results)}/{len(jobs)})", flush=True)
    results.sort(key=lambda r: r["seed"])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({**meta, "experiment": args.experiment, "results": results}, default=float))
    print(f"wrote {out_path}")


if __name__ == "__main__":
    main()
