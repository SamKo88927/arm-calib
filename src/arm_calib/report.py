"""Aggregate out/eval_results.json into Markdown tables (out/report.md)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from .calibrate import Calibration
from .evaluate import heldout_points, score
from .scene import random_truth

STAGES = ["tsai", "park", "horaud", "andreff", "daniilidis", "ba_rigid", "ba_fixed_intr", "ba"]


def mp(x: list[float] | np.ndarray) -> str:
    x = np.asarray(x, float)
    if x.size == 0:
        return "n/a"
    return f"{np.median(x):.2f} / {np.percentile(x, 95):.2f}"


def _stat(x: np.ndarray) -> list[float]:
    return [round(float(np.median(x)), 4), round(float(np.percentile(x, 95)), 4), int(x.size)] if x.size else []


def configs_of(results: list[dict], n: int, s: float) -> list[dict]:
    out = []
    for r in results:
        for c in r["configs"]:
            if c["n_poses"] == n and abs(c["joint_noise_deg"] - s) < 1e-9:
                out.append(c)
    return out


def pooled(cs: list[dict], stage: str, key: str) -> np.ndarray:
    vals: list[float] = []
    for c in cs:
        if "error" in c:
            continue
        v = c["floor"][key] if stage == "floor" else c["stages"][stage][key]
        vals.extend(v if isinstance(v, list) else [v])
    return np.asarray(vals, float)


def floor_sweep(eval_q: list[list[float]], seeds: int, sigmas: list[float]) -> list[tuple[float, str, str]]:
    """True calibration, noisy query joints only: the best any calibration can do at that encoder noise."""
    rows = []
    for s in sigmas:
        e0, e30 = [], []
        for seed in range(seeds):
            truth = random_truth(np.random.default_rng(1000 + seed))
            rng = np.random.default_rng([seed, 777])
            qe = [np.asarray(q) for q in eval_q]
            held = heldout_points(truth, qe, rng)
            qn = [q + rng.normal(0, math.radians(s), 5) for q in qe]
            tc = Calibration(truth.K, truth.dist, truth.T_l5_cam, truth.boards, "truth")
            r = score(truth, tc, held, qe, qn)
            e0 += r["e2e_z0_mm"]
            e30 += r["e2e_z30_mm"]
        rows.append((s, mp(e0), mp(e30)))
    return rows


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--results", type=Path, default=Path("out/eval_results.json"))
    ap.add_argument("--out", type=Path, default=Path("out/report.md"))
    args = ap.parse_args()
    d = json.loads(args.results.read_text())
    R = d["results"]
    L: list[str] = []
    n_seeds = len(R)
    errs = [
        (r["seed"], c["n_poses"], c["joint_noise_deg"], c["error"]) for r in R for c in r["configs"] if "error" in c
    ]
    L.append(
        f"Seeds: {n_seeds}. Held-out working poses: {len(d['eval_poses'])}. Pixel noise 0.5 px (per axis) on every "
        f"detected corner and on every held-out pixel. Failed calibrations: {len(errs)}."
    )
    if errs:
        L.append("Failures: " + "; ".join(f"seed {s} N={n} σ={g}: {e}" for s, n, g, e in errs))
    det = [r["detection_err_px"] for r in R]
    L.append(
        f"Raw ChArUco detection error vs. truth (before the added 0.5 px), median over seeds of the per-seed "
        f"median / p95 / max: {np.median([x['median'] for x in det]):.3f} / {np.median([x['p95'] for x in det]):.3f} / "
        f"{np.median([x['max'] for x in det]):.1f} px. Frames with any detection: "
        f"{min(r['frames_with_detection'] for r in R)}-{max(r['frames_with_detection'] for r in R)} of 40."
    )
    ud = [
        (r["upside_down"], c["stages"]["ba"]["upside_down_detected"])
        for r in R
        for c in r["configs"]
        if "error" not in c
    ]
    L.append(
        f"Upside-down image: {sum(a for a, _ in ud)} of {len(ud)} runs had an upside-down true mount; "
        f"orientation reported correctly in {sum(a == b for a, b in ud)} of {len(ud)}."
    )
    L.append("")

    L.append("### Held-out 3D error at grasp height, final pipeline (`ba`), mm, median / p95")
    L.append("")
    L.append(
        "e2e = query joints carry the same encoder noise (what the robot gets). calib = exact query joints "
        "(calibration error only). floor = TRUE calibration + noisy query joints (no calibration can beat it)."
    )
    L.append("")
    L.append(
        "| poses | joint σ (deg) | e2e z=0 | e2e z=30 | calib z=0 | calib z=30 | floor z=0 | floor z=30 "
        "| hand-eye t mm | hand-eye r deg |"
    )
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for n, s in d["configs"]:
        cs = configs_of(R, n, s)
        L.append(
            f"| {n} | {s} | {mp(pooled(cs, 'ba', 'e2e_z0_mm'))} | {mp(pooled(cs, 'ba', 'e2e_z30_mm'))} | "
            f"{mp(pooled(cs, 'ba', 'calib_z0_mm'))} | {mp(pooled(cs, 'ba', 'calib_z30_mm'))} | "
            f"{mp(pooled(cs, 'floor', 'e2e_z0_mm'))} | {mp(pooled(cs, 'floor', 'e2e_z30_mm'))} | "
            f"{mp(pooled(cs, 'ba', 'he_t_mm'))} | {mp(pooled(cs, 'ba', 'he_r_deg'))} |"
        )
    L.append("")

    for n, s in ((20, 0.5), (40, 0.5), (20, 0.3), (40, 0.3)):
        cs = configs_of(R, n, s)
        if not cs:
            continue
        picks: dict[str, int] = {}
        for c in cs:
            if "error" not in c:
                picks[c["init_pick"]] = picks.get(c["init_pick"], 0) + 1
        L.append(f"### Method comparison, {n} poses, joint σ {s}°, median / p95 over {len(cs)} seeds")
        L.append("")
        L.append("| stage | hand-eye t mm | hand-eye r deg | lens rms px | calib z=0 mm | e2e z=0 mm |")
        L.append("|---|---|---|---|---|---|")
        for st in STAGES:
            L.append(
                f"| {st} | {mp(pooled(cs, st, 'he_t_mm'))} | {mp(pooled(cs, st, 'he_r_deg'))} | "
                f"{mp(pooled(cs, st, 'lens_rms_px'))} | {mp(pooled(cs, st, 'calib_z0_mm'))} | "
                f"{mp(pooled(cs, st, 'e2e_z0_mm'))} |"
            )
        L.append("")
        L.append(f"BA start picked by board scatter (no truth used): {picks}")
        L.append("")

    L.append("### Intrinsics error, final pipeline, |estimate - truth|, median / p95 (px)")
    L.append("")
    L.append("| poses | joint σ | fx | fy | cx | cy | whole-lens rms | whole-lens max |")
    L.append("|---|---|---|---|---|---|---|---|")
    for n, s in d["configs"]:
        cs = configs_of(R, n, s)
        a = {k: np.abs(pooled(cs, "ba", k)) for k in ("fx_err", "fy_err", "cx_err", "cy_err")}
        L.append(
            f"| {n} | {s} | {mp(a['fx_err'])} | {mp(a['fy_err'])} | {mp(a['cx_err'])} | {mp(a['cy_err'])} | "
            f"{mp(pooled(cs, 'ba', 'lens_rms_px'))} | {mp(pooled(cs, 'ba', 'lens_max_px'))} |"
        )
    L.append("")

    L.append("### Board position error, final pipeline, 40 poses, σ 0.5°, mm, median / p95")
    L.append("")
    cs = configs_of(R, 40, 0.5)
    bt: dict[str, list[float]] = {}
    for c in cs:
        if "error" not in c:
            for b, v in c["stages"]["ba"]["board_t_mm"].items():
                bt.setdefault(b, []).append(v)
    L.append("| board | " + " | ".join(sorted(bt)) + " |")
    L.append("|---|" + "---|" * len(bt))
    L.append("| error | " + " | ".join(mp(bt[b]) for b in sorted(bt)) + " |")
    L.append("")

    L.append("### Floor: true calibration, encoder noise at the query pose only, mm, median / p95")
    L.append("")
    L.append("| joint σ (deg) | z=0 | z=30 |")
    L.append("|---|---|---|")
    for s, a, b in floor_sweep(d["eval_poses"], n_seeds, [0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5]):
        L.append(f"| {s} | {a} | {b} |")
    L.append("")
    text = "\n".join(L)
    args.out.write_text(text)
    # Small machine-readable summary (median, p95, n) for the figures; the raw results are not committed.
    summ: dict = {"seeds": n_seeds, "configs": {}}
    for n, s in d["configs"]:
        cs = configs_of(R, n, s)
        summ["configs"][f"{n}|{s}"] = {
            k: _stat(pooled(cs, st, key))
            for k, st, key in (
                ("e2e_z0", "ba", "e2e_z0_mm"),
                ("calib_z0", "ba", "calib_z0_mm"),
                ("floor_z0", "floor", "e2e_z0_mm"),
                ("he_t_mm", "ba", "he_t_mm"),
                ("he_r_deg", "ba", "he_r_deg"),
            )
        }
    args.out.with_name("eval_summary.json").write_text(json.dumps(summ, indent=1))
    print(text)


if __name__ == "__main__":
    main()
