"""Monte-Carlo evaluation against simulation truth.

Per seed: random true camera (intrinsics, distortion, mount incl. 50 % upside-down) and board placement; render the
capture plan once with the true joints and detect once (joint noise does not change the images). Then, for every
(number of poses, joint noise) configuration: add joint noise to the measured joints and 0.5 px noise to the
detected corners, calibrate, and score:

  * intrinsics: fx, fy, cx, cy errors and the image-wide reprojection difference of the whole lens model;
  * hand-eye: translation (mm) and rotation (deg) error of camera-in-link5;
  * held-out 3D error (the main number): on held-out 'working' poses looking at the grasp area, table points at
    z = 0 and z = 30 mm are projected with the TRUE model, given 0.5 px noise, then back-projected with the ESTIMATED
    model through FK of the measured joints onto the known plane; error = 3D distance to the true point.
    'e2e' = query joints carry the same encoder noise (what the robot will see),
    'calib' = query joints exact (isolates calibration quality),
    'floor' = true calibration with noisy query joints (no calibration can beat this).
"""

from __future__ import annotations

import json
import math
import multiprocessing as mp
import time
from pathlib import Path

import cv2
import numpy as np

from .boards import corners_3d
from .calibrate import Calibration, Frame, backproject_to_plane, calibrate
from .detect import BoardDetection, detect
from .geometry import fk_link5, inv, rot_angle_deg, undistort_exact
from .scene import Truth, WristCamRenderer, project_board_corners, random_truth

PIXEL_NOISE = 0.5
CONFIGS = [(n, s) for s in (0.3, 0.5) for n in (10, 20, 30, 40)] + [(n, s) for n in (20, 40) for s in (0.0, 1.0)]
GRASP_X = (0.15, 0.30)
GRASP_Y = (-0.10, 0.10)
HEIGHTS = (0.0, 0.030)


def lens_diff_px(truth: Truth, cal: Calibration) -> tuple[float, float]:
    """Pixel difference between true and estimated lens models over the image: take each pixel, find its ray with
    the true model, project the ray with the estimated model. Returns (rms, max)."""
    u, v = np.meshgrid(np.linspace(0, truth.W - 1, 33), np.linspace(0, truth.H - 1, 19))
    px = np.c_[u.ravel(), v.ravel()]
    xy = undistort_exact(px, truth.K, truth.dist)
    P = np.c_[xy, np.ones(len(xy))]
    proj, _ = cv2.projectPoints(P, np.zeros(3), np.zeros(3), cal.K, cal.dist)
    e = np.linalg.norm(proj.reshape(-1, 2) - px, axis=1)
    return float(np.sqrt(np.mean(e**2))), float(e.max())


def heldout_points(
    truth: Truth, q_eval: list[np.ndarray], rng: np.random.Generator
) -> list[tuple[int, float, np.ndarray, np.ndarray]]:
    """[(eval pose index, plane height, true 3D points (N,3), noisy pixels (N,2))]."""
    gx, gy = np.meshgrid(np.arange(GRASP_X[0], GRASP_X[1] + 1e-9, 0.01), np.arange(GRASP_Y[0], GRASP_Y[1] + 1e-9, 0.01))
    out = []
    for k, q in enumerate(q_eval):
        T_cw = inv(fk_link5(q, truth.kin) @ truth.T_l5_cam)
        for h in HEIGHTS:
            P = np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, h)]
            Pc = (T_cw[:3, :3] @ P.T).T + T_cw[:3, 3]
            front = Pc[:, 2] > 0.03
            px, _ = cv2.projectPoints(Pc[front], np.zeros(3), np.zeros(3), truth.K, truth.dist)
            px = px.reshape(-1, 2)
            ins = (px[:, 0] >= 0) & (px[:, 0] < truth.W) & (px[:, 1] >= 0) & (px[:, 1] < truth.H)
            if ins.sum() == 0:
                continue
            out.append((k, h, P[front][ins], px[ins] + rng.normal(0, PIXEL_NOISE, (int(ins.sum()), 2))))
    return out


def score(truth: Truth, cal: Calibration, held: list, q_eval: list[np.ndarray], q_eval_noisy: list[np.ndarray]) -> dict:
    X = truth.T_l5_cam
    r = {
        "fx_err": cal.K[0, 0] - truth.K[0, 0],
        "fy_err": cal.K[1, 1] - truth.K[1, 1],
        "cx_err": cal.K[0, 2] - truth.K[0, 2],
        "cy_err": cal.K[1, 2] - truth.K[1, 2],
        "he_t_mm": 1000 * float(np.linalg.norm(cal.T_l5_cam[:3, 3] - X[:3, 3])),
        "he_r_deg": rot_angle_deg(cal.T_l5_cam[:3, :3].T @ X[:3, :3]),
        "board_t_mm": {
            b: 1000 * float(np.linalg.norm(T[:3, 3] - truth.boards[b][:3, 3])) for b, T in cal.boards.items()
        },
    }
    r["lens_rms_px"], r["lens_max_px"] = lens_diff_px(truth, cal)
    for tag, qs in (("calib", q_eval), ("e2e", q_eval_noisy)):
        for h in HEIGHTS:
            errs = [
                np.linalg.norm(backproject_to_plane(px, qs[k], cal, hh) - P, axis=1) for k, hh, P, px in held if hh == h
            ]
            r[f"{tag}_z{round(h * 1000)}_mm"] = (1000 * np.concatenate(errs)).tolist() if errs else []
    return r


def run_seed(args: tuple[int, list[list[float]], list[list[float]], list[tuple[int, float]]]) -> dict:
    seed, plan_q, eval_q, configs = args
    t0 = time.time()
    rng = np.random.default_rng(1000 + seed)
    truth = random_truth(rng)
    r = WristCamRenderer(truth)
    dets: list[list[BoardDetection]] = []
    det_err = []
    for q in plan_q:
        img = r.render(np.asarray(q), rng)
        ds = detect(img)
        for d in ds:
            px, _ = project_board_corners(truth, np.asarray(q), d.board, corners_3d(d.board)[d.ids])
            det_err.append(np.linalg.norm(d.corners - px, axis=1))
        dets.append(ds)
    r.close()
    det_err = np.concatenate(det_err) if det_err else np.zeros(1)
    q_eval = [np.asarray(q) for q in eval_q]
    held = heldout_points(truth, q_eval, rng)
    out = {
        "seed": seed,
        "upside_down": truth.upside_down,
        "frames_with_detection": sum(1 for d in dets if d),
        "detection_err_px": {
            "median": float(np.median(det_err)),
            "p95": float(np.percentile(det_err, 95)),
            "max": float(det_err.max()),
            "n": int(det_err.size),
        },
        "configs": [],
    }
    for n, sig in configs:
        crng = np.random.default_rng([seed, n, int(sig * 100)])
        frames = []
        for q, ds in zip(plan_q[:n], dets[:n]):
            qm = np.asarray(q) + crng.normal(0, math.radians(sig), 5)
            nd = [BoardDetection(d.board, d.ids, d.corners + crng.normal(0, PIXEL_NOISE, d.corners.shape)) for d in ds]
            frames.append(Frame(qm, nd))
        q_eval_noisy = [q + crng.normal(0, math.radians(sig), 5) for q in q_eval]
        try:
            res = calibrate(frames, (truth.W, truth.H), joint_sigma_deg=0.4, pixel_sigma=PIXEL_NOISE)
        except Exception as e:  # recorded and counted in the report, never hidden
            out["configs"].append({"n_poses": n, "joint_noise_deg": sig, "error": repr(e)})
            continue
        entry = {"n_poses": n, "joint_noise_deg": sig, "init_pick": res["ba"].info["init"], "stages": {}}
        for name, cal in res.items():
            s = score(truth, cal, held, q_eval, q_eval_noisy)
            s["upside_down_detected"] = bool(cal.T_l5_cam[:3, 1] @ np.array([0, 1.0, 0]) < 0)
            entry["stages"][name] = s
        # Floor: the true calibration with noisy query joints.
        tc = Calibration(truth.K, truth.dist, truth.T_l5_cam, truth.boards, "truth")
        f = score(truth, tc, held, q_eval, q_eval_noisy)
        entry["floor"] = {k: v for k, v in f.items() if k.startswith("e2e")}
        out["configs"].append(entry)
    out["seconds"] = time.time() - t0
    return out


def main() -> None:
    import argparse

    from .plan import eval_poses

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan", type=Path, default=Path("out/capture_plan.json"))
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--workers", type=int, default=max(1, (mp.cpu_count() or 2) - 2))
    ap.add_argument("--out", type=Path, default=Path("out/eval_results.json"))
    ap.add_argument("--quick", action="store_true", help="only N=20 and N=40 at 0.5 deg")
    args = ap.parse_args()
    plan = json.loads(args.plan.read_text())
    plan_q = [p["joints_rad"] for p in plan["poses"]]
    eval_q = [q.tolist() for q in eval_poses()]
    configs = [(20, 0.5), (40, 0.5)] if args.quick else CONFIGS
    jobs = [(s, plan_q, eval_q, configs) for s in range(args.seeds)]
    ctx = mp.get_context("spawn")
    results = []
    with ctx.Pool(args.workers) as pool:
        for res in pool.imap_unordered(run_seed, jobs):
            results.append(res)
            print(f"seed {res['seed']} done in {res['seconds']:.0f}s ({len(results)}/{len(jobs)})", flush=True)
    results.sort(key=lambda r: r["seed"])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"eval_poses": eval_q, "configs": configs, "results": results}, default=float))
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
