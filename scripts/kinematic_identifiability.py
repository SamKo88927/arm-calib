"""Which kinematic parameters (joint zero offsets and link-position errors) can eye-in-hand board views identify?

Numerical Jacobian of the noise-free reprojection residuals at the truth, on the 40 capture-plan poses, over

  * the hand-eye (6), every board pose (6 each)   -- always free in the calibration,
  * 5 joint zero offsets (base, shoulder, elbow, wrist pitch, wrist roll),
  * 13 link-position errors (``Kinematics.link_dpos``: base height, and x/y/z of link2..link5 in the parent frame).

Prints the null space of the kinematic block (directions the data cannot see at all), the parameter subset
``calibrate.IDENTIFIABLE_LINK_PARAMS`` that the calibration estimates, and the predicted 1-sigma uncertainty of every
estimated parameter with 0.5 px corner noise and the per-frame joint corrections (0.4 deg prior) of the bundle
adjustment as nuisance parameters.

    uv run python scripts/kinematic_identifiability.py [--seeds 0 1 2] [--out out/identifiability.json]
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize._numdiff import approx_derivative

from arm_calib.boards import corners_3d
from arm_calib.calibrate import IDENTIFIABLE_LINK_PARAMS, LINK_PARAM_NAMES, OBSERVABLE_OFFSET_JOINTS
from arm_calib.geometry import Kinematics, T_from_vec, fk_link5, inv, rvec, vec_from_T
from arm_calib.scene import project_board_corners, random_truth

JOINTS = ("base", "shoulder", "elbow", "wrist_pitch", "wrist_roll")
PIXEL_SIGMA = 0.5
JOINT_PRIOR_DEG = 0.4


def analyse(seed: int, qs: list[np.ndarray]) -> dict:
    t = random_truth(np.random.default_rng(1000 + seed))
    obs = []
    for k, q in enumerate(qs):
        for b in t.boards:
            P = corners_3d(b)
            px, z = project_board_corners(t, q, b, P)
            ok = (z > 0.02) & (px[:, 0] > 0) & (px[:, 0] < t.W) & (px[:, 1] > 0) & (px[:, 1] < t.H)
            if ok.sum() >= 8:
                obs.append((k, b, P[ok]))
    names = sorted(t.boards)
    nb = 6 + 6 * len(names)
    n_kin = 5 + len(LINK_PARAM_NAMES)
    n_frames = len(qs)

    def res(x: np.ndarray) -> np.ndarray:
        X = T_from_vec(x[:6])
        off = x[nb : nb + 5]
        dpos = np.zeros((6, 3))
        for (body, axis), v in zip(LINK_PARAM_NAMES, x[nb + 5 : nb + n_kin], strict=True):
            dpos[body, axis] = v
        dq = x[nb + n_kin :].reshape(n_frames, 5)
        out = []
        for k, b, P in obs:
            i = names.index(b)
            kin = Kinematics(off + dq[k], dpos)
            T = inv(fk_link5(qs[k], kin) @ X) @ T_from_vec(x[6 + 6 * i : 12 + 6 * i])
            pr, _ = cv2.projectPoints(P, rvec(T[:3, :3]), T[:3, 3], t.K, t.dist)
            out.append(pr.ravel())
        return np.concatenate(out)

    x0 = np.concatenate(
        [vec_from_T(t.T_l5_cam)] + [vec_from_T(t.boards[n]) for n in names] + [np.zeros(n_kin + 5 * n_frames)]
    )
    J = approx_derivative(res, x0, method="3-point") * 1e-3  # columns per mrad / mm
    Jg = J[:, : nb + n_kin]  # without the per-frame corrections
    kin_names = [f"offset_{j}" for j in JOINTS] + [LINK_PARAM_LABELS[p] for p in LINK_PARAM_NAMES]
    # Null space of the full (geometry) block, restricted to the kinematic parameters.
    _, S, Vt = np.linalg.svd(Jg, full_matrices=False)
    rel = S / S[0]
    null = Vt[rel < 1e-7]
    null_dirs = []
    for v in null:
        kv = v[nb:]
        big = np.argsort(-np.abs(kv))[:4]
        null_dirs.append({kin_names[i]: round(float(kv[i]), 3) for i in big if abs(kv[i]) > 0.05})
    # Estimated set: hand-eye, boards, offsets of OBSERVABLE_OFFSET_JOINTS, IDENTIFIABLE_LINK_PARAMS.
    est_kin = [5 + LINK_PARAM_NAMES.index(p) for p in IDENTIFIABLE_LINK_PARAMS]
    est_cols = list(range(nb)) + [nb + j for j in OBSERVABLE_OFFSET_JOINTS] + [nb + c for c in est_kin]
    s_est = np.linalg.svd(Jg[:, est_cols], compute_uv=False)
    # Predicted covariance: pixel noise, plus per-frame joint corrections with a Gaussian prior (nuisance).
    # Variants: the pipeline's 0.4 deg prior; 0.1 deg (averaged, well-repeating readings); exact joints (no
    # corrections); and board poses known from an external measurement (board columns removed).
    dq_cols = list(range(nb + n_kin, J.shape[1]))
    labels = [kin_names[j] for j in OBSERVABLE_OFFSET_JOINTS] + [kin_names[c] for c in est_kin]

    def predicted(prior_deg: float | None, boards_known: bool = False) -> dict[str, float]:
        cols = [c for c in est_cols if not (boards_known and 6 <= c < nb)]
        n_geo = len(cols)
        if prior_deg is None:
            A = J[:, cols] / PIXEL_SIGMA
        else:
            A = np.vstack(
                [
                    J[:, cols + dq_cols] / PIXEL_SIGMA,
                    np.hstack(
                        [np.zeros((len(dq_cols), n_geo)), np.eye(len(dq_cols)) / (1000 * math.radians(prior_deg))]
                    ),
                ]
            )
        sd = np.sqrt(np.diag(np.linalg.inv(A.T @ A)))[:n_geo][-len(labels) :]
        return {
            lab: round(float(np.degrees(s / 1000)) if lab.startswith("offset") else float(s), 4)
            for lab, s in zip(labels, sd, strict=True)
        }

    return {
        "seed": seed,
        "board_views": len(obs),
        "n_corners": int(sum(len(P) for _, _, P in obs)),
        "geometry_parameters": int(Jg.shape[1]),
        "rank_all_kinematic_free": int(np.sum(rel > 1e-7)),
        "null_directions": null_dirs,
        "estimated_set_condition_number": float(s_est[0] / s_est[-1]),
        "estimated_set_full_rank": bool(s_est[-1] / s_est[0] > 1e-7),
        "predicted_sigma_units": "deg for offsets, mm for links",
        "predicted_sigma": {
            "prior_0.4deg": predicted(JOINT_PRIOR_DEG),
            "prior_0.1deg": predicted(0.1),
            "exact_joints": predicted(None),
            "prior_0.4deg_boards_known": predicted(JOINT_PRIOR_DEG, boards_known=True),
        },
    }


LINK_PARAM_LABELS = {
    (0, 2): "base_height_z",
    **{
        (b, a): f"{n}_{'xyz'[a]}" for b, n in ((2, "link2"), (3, "link3"), (4, "link4"), (5, "link5")) for a in range(3)
    },
}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan", type=Path, default=Path("out/capture_plan.json"))
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--out", type=Path, default=Path("out/identifiability.json"))
    args = ap.parse_args()
    plan = json.loads(args.plan.read_text())
    qs = [np.array(p["joints_rad"]) for p in plan["poses"]]
    out = [analyse(s, qs) for s in args.seeds]
    args.out.write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
