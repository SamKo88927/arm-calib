"""Which joint zero offsets can eye-in-hand board views identify? Numerical Jacobian of the noise-free reprojection
residuals over (hand-eye, every board pose, 5 joint offsets) at the truth, on the capture-plan poses, then the
singular values with and without the base (0) and roll (4) offsets.

    uv run python scripts/offset_identifiability.py [seed]
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize._numdiff import approx_derivative

from arm_calib.boards import corners_3d
from arm_calib.geometry import T_from_vec, fk_link5, inv, rvec, vec_from_T
from arm_calib.scene import project_board_corners, random_truth


def main() -> None:
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    plan = json.loads(Path("out/capture_plan.json").read_text())
    qs = [np.array(p["joints_rad"]) for p in plan["poses"]]
    t = random_truth(np.random.default_rng(seed))
    obs = []
    for k, q in enumerate(qs):
        for b in t.boards:
            P = corners_3d(b)
            px, z = project_board_corners(t, q, b, P)
            ok = (z > 0.02) & (px[:, 0] > 0) & (px[:, 0] < t.W) & (px[:, 1] > 0) & (px[:, 1] < t.H)
            if ok.sum() >= 8:
                obs.append((k, b, P[ok]))
    names = sorted(t.boards)

    def res(x: np.ndarray) -> np.ndarray:
        X = T_from_vec(x[:6])
        off = x[6 + 6 * len(names) :]
        out = []
        for k, b, P in obs:
            i = names.index(b)
            T = inv(fk_link5(qs[k] + off) @ X) @ T_from_vec(x[6 + 6 * i : 12 + 6 * i])
            pr, _ = cv2.projectPoints(P, rvec(T[:3, :3]), T[:3, 3], t.K, t.dist)
            out.append(pr.ravel())
        return np.concatenate(out)

    x0 = np.concatenate([vec_from_T(t.T_l5_cam)] + [vec_from_T(t.boards[n]) for n in names] + [np.zeros(5)])
    J = approx_derivative(res, x0, method="3-point") * 1e-3  # columns per mrad / mm
    n = J.shape[1]
    print(f"seed {seed}: {len(obs)} board views, {n} parameters")
    _, S, Vt = np.linalg.svd(J, full_matrices=False)
    print("smallest relative singular values:", (S[-4:] / S[0]).round(12))
    for v in Vt[-2:]:
        print("null direction, offset part (base, shoulder, elbow, pitch, roll):", v[-5:].round(3))
    for fixed in [(), (0,), (4,), (0, 4)]:
        keep = [i for i in range(n) if not (i >= n - 5 and i - (n - 5) in fixed)]
        s = np.linalg.svd(J[:, keep], compute_uv=False)
        print(f"offsets fixed {fixed}: condition number {s[0] / s[-1]:.4g}")


if __name__ == "__main__":
    main()
