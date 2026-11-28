"""Simulated capture session: render the capture plan with a random true camera, write the same dataset layout a
hardware session must produce (frames.json + images/), plus truth.json (simulation only; the calibrator never reads it).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

from .scene import Truth, WristCamRenderer, random_truth


def truth_json(t: Truth) -> dict:
    return {
        "image_size": [t.W, t.H],
        "K": t.K.tolist(),
        "dist": t.dist.tolist(),
        "T_link5_camera": t.T_l5_cam.tolist(),
        "T_world_board": {k: v.tolist() for k, v in t.boards.items()},
        "upside_down": t.upside_down,
    }


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--plan", type=Path, default=Path("out/capture_plan.json"))
    ap.add_argument("--out", type=Path, default=Path("out/sim_session"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--joint-noise-deg", type=float, default=0.4)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    truth = random_truth(rng)
    plan = json.loads(args.plan.read_text())
    r = WristCamRenderer(truth)
    (args.out / "images").mkdir(parents=True, exist_ok=True)
    frames = []
    for p in plan["poses"]:
        q = np.array(p["joints_rad"])
        img = r.render(q, rng)
        name = f"images/{p['index']:03d}.png"
        cv2.imwrite(str(args.out / name), img)
        q_meas = q + rng.normal(0, math.radians(args.joint_noise_deg), 5)
        frames.append({"image": name, "joints_rad": q_meas.tolist(), "plan_index": p["index"]})
    r.close()
    (args.out / "frames.json").write_text(json.dumps({"image_size": [truth.W, truth.H], "frames": frames}, indent=1))
    (args.out / "truth.json").write_text(json.dumps(truth_json(truth), indent=1))
    print(f"wrote {len(frames)} frames to {args.out}")


if __name__ == "__main__":
    main()
