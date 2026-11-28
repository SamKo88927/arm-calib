"""How much does the gripper in the image hurt? Re-run a few seeds with roarm_mcp's primitive hand/jaw boxes VISIBLE
to the wrist camera (worst case: those boxes are larger than the real jaws) and compare with the default run.
"""

from __future__ import annotations

import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np


def _run(args):
    hidden, seed, plan_q, eval_q = args
    from arm_calib import scene
    from arm_calib.evaluate import run_seed

    scene.HIDDEN_BODIES = hidden
    r = run_seed((seed, plan_q, eval_q, [(20, 0.5), (40, 0.5)]))
    rows = []
    for c in r["configs"]:
        if "error" in c:
            rows.append((hidden, seed, c["n_poses"], "ERROR", c["error"][:80]))
            continue
        s = c["stages"]["ba"]
        rows.append(
            (
                hidden,
                seed,
                c["n_poses"],
                r["frames_with_detection"],
                s["he_t_mm"],
                s["he_r_deg"],
                float(np.median(s["calib_z0_mm"])),
                float(np.percentile(s["calib_z0_mm"], 95)),
            )
        )
    return rows


def main() -> None:
    from arm_calib.plan import eval_poses

    seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    plan = json.loads(Path("out/capture_plan.json").read_text())
    plan_q = [p["joints_rad"] for p in plan["poses"]]
    eval_q = [q.tolist() for q in eval_poses()]
    jobs = [(h, s, plan_q, eval_q) for h in (("link5", "jaw"), ()) for s in range(seeds)]
    with mp.get_context("spawn").Pool(min(10, len(jobs))) as pool:
        rows = [r for rs in pool.map(_run, jobs) for r in rs]
    print("gripper | seed | poses | frames detected | hand-eye mm | hand-eye deg | calib z0 median | p95")
    for r in sorted(rows, key=lambda r: (r[2], r[1], len(r[0]))):
        tag = "hidden " if r[0] else "VISIBLE"
        print(tag, *[f"{v:.2f}" if isinstance(v, float) else v for v in r[1:]])
    for n in (20, 40):
        for hidden in (("link5", "jaw"), ()):
            sel = [r for r in rows if r[0] == hidden and r[2] == n and r[3] != "ERROR"]
            errs = sum(1 for r in rows if r[0] == hidden and r[2] == n and r[3] == "ERROR")
            print(
                f"N={n} gripper {'hidden' if hidden else 'VISIBLE'}: frames {np.mean([r[3] for r in sel]):.1f}/40, "
                f"hand-eye {np.median([r[4] for r in sel]):.2f} mm {np.median([r[5] for r in sel]):.3f} deg, "
                f"calib z0 median {np.median([r[6] for r in sel]):.2f} mm, failures {errs}"
            )


if __name__ == "__main__":
    main()
