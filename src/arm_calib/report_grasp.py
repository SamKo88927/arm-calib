"""Tables for the grasp-time experiments: out/grasp_{reloc,kin}_raw.json -> out/grasp_report.md (+ a small
out/grasp_summary.json with the same numbers)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

RELOC_ROWS = [
    ("calib", "exact joints (calibration error only)"),
    ("fk1", "FK, one joint reading (old e2e)"),
    ("avg4", "FK, mean of 4 readings, pure jitter"),
    ("avg16", "FK, mean of 16 readings, pure jitter"),
    ("mixed16", "FK, mean of 16, half the variance per-visit"),
    ("pnp_A", "PnP on board A"),
    ("fused_A", "joint refinement on board A"),
    ("pnp_A_px1.5", "PnP on A, 1.5 px corner noise"),
    ("pnp_A_occluded", "PnP on A, object hides A within 60 mm"),
    ("pnp_A_patch", "PnP on a 72 x 72 mm patch of A"),
]


def stats(x) -> tuple[float, float] | None:
    x = np.asarray(x, float)
    if x.size == 0:
        return None
    return float(np.median(x)), float(np.percentile(x, 95))


def fmt(s) -> str:
    return "n/a" if s is None else f"{s[0]:.2f} / {s[1]:.2f}"


def pool(results: list[dict], path: list[str], key: str) -> list[float]:
    vals: list[float] = []
    for r in results:
        d = r
        for p in path:
            d = d.get(p, {}) if isinstance(d, dict) else {}
        vals.extend(d.get(key, []) if isinstance(d, dict) else [])
    return vals


def reloc_tables(d: dict, L: list[str], summary: dict) -> None:
    R = d["results"]
    sig = [str(s) for s in d["sigmas"]]
    errs = [(r["seed"], s) for r in R for s in sig if "error" in r["sigmas"].get(s, {})]
    vis = [r["visibility"] for r in R]
    a = np.concatenate([v["A_corners_eval"] for v in vis])
    c = np.concatenate([v["C_corners_eval"] for v in vis])
    cv = np.concatenate([v["C_corners_cview"] for v in vis])
    dist = [x for v in vis for x in v["cview_cam_dist_mm"] if x is not None]
    L.append(
        f"Seeds {len(R)}, {len(d['eval_poses'])} held-out working poses x 3 noise draws each; failed calibrations "
        f"{len(errs)}. Rendered query images."
    )
    L.append(
        f"Board A corners detected at the working poses: min {a.min()}, median {np.median(a):.0f}. C-board corners "
        f"at the working poses: {int((c >= 8).sum())} of {c.size} views have >= 8 (max {c.max()}). Held-out C-view "
        f"poses: {len(d['cview_poses'])}, C corners median {np.median(cv):.0f} (min {cv.min()}), camera-to-board "
        f"{min(dist):.0f}-{max(dist):.0f} mm."
    )
    L.append("")
    for metric, title in (
        ("z0", "target on the table (z = 0)"),
        ("z30", "target at z = 30 mm"),
        ("tcp", "tool-centre-point position"),
    ):
        L.append(f"### {title}: error in mm, median / p95, by joint noise σ (simulation)")
        L.append("")
        L.append("| method | " + " | ".join(f"σ {s}°" for s in sig) + " | failures |")
        L.append("|---|" + "---|" * (len(sig) + 1))
        for m, label in RELOC_ROWS:
            cells, fails, n = [], 0, 0
            for s in sig:
                st = stats(pool(R, ["sigmas", s, m], metric))
                cells.append(fmt(st))
                summary.setdefault("reloc", {}).setdefault(m, {}).setdefault(metric, {})[s] = st
                f = pool(R, ["sigmas", s, m], "fail")
                fails += int(sum(f))
                n += len(f)
            L.append(f"| {label} (`{m}`) | " + " | ".join(cells) + f" | {fails}/{n} |")
        L.append("")
    L.append(
        "### C landmarks, held-out C-view poses: points in the board plane within 100 mm of its centre, mm, "
        "median / p95 (simulation)"
    )
    L.append("")
    L.append("| method | metric | " + " | ".join(f"σ {s}°" for s in sig) + " | failures |")
    L.append("|---|---|" + "---|" * (len(sig) + 1))
    for m in ("fk1_C", "pnp_C", "fused_C"):
        for metric in ("plane", "tcp"):
            cells = []
            for s in sig:
                st = stats(pool(R, ["sigmas", s, m], metric))
                cells.append(fmt(st))
                summary.setdefault("reloc", {}).setdefault(m, {}).setdefault(metric, {})[s] = st
            f = [x for s in sig for x in pool(R, ["sigmas", s, m], "fail")]
            L.append(f"| `{m}` | {metric} | " + " | ".join(cells) + f" | {int(sum(f))}/{len(f)} |")
    L.append("")
    L.append("### By camera-to-target range (C-view poses, all σ pooled; working poses for board A), mm, median / p95")
    L.append("")
    bins = [(0, 300), (300, 450), (450, 2000)]
    L.append("| method | " + " | ".join(f"{lo}-{hi if hi < 2000 else ''} mm" for lo, hi in bins) + " |")
    L.append("|---|" + "---|" * len(bins))
    for m, key in (
        ("fk1_C", "plane"),
        ("pnp_C", "plane"),
        ("fused_C", "plane"),
        ("pnp_A", "z0"),
        ("pnp_A_patch", "z0"),
    ):
        e = np.asarray([x for s in sig for x in pool(R, ["sigmas", s, m], key)])
        rg = np.asarray([x for s in sig for x in pool(R, ["sigmas", s, m], key + "_range")])
        cells = []
        for lo, hi in bins:
            sel = (rg >= lo) & (rg < hi)
            cells.append(f"{fmt(stats(e[sel]))} (n={int(sel.sum())})" if sel.any() else "n/a")
        L.append(f"| `{m}` | " + " | ".join(cells) + " |")
    L.append("")


def kin_tables(d: dict, L: list[str], summary: dict) -> None:
    R = d["results"]
    L.append(
        f"Seeds {len(R)}. Truth: joint zero offsets uniform ±{d['offset_deg']}° on all five joints, link positions "
        f"±{d['link_mm']} mm per axis. Score = where the tool really lands when commanded to the estimated "
        "target (vertical tool, roll 0), held-out working poses x 3 draws, targets at z = 0 and 30 mm pooled."
    )
    errs = [(r["seed"], k) for r in R for k, v in r["scenarios"].items() if "error" in v]
    L.append(f"Failed calibrations: {len(errs)}{': ' + str(errs) if errs else ''}.")
    L.append("")
    L.append(
        "| truth | joint σ | pipeline | landing, exact query joints | landing, FK of 1 reading | landing, PnP on A | "
        "offset error deg (shoulder, elbow, wrist pitch): median |abs| / p95 |abs| |"
    )
    L.append("|---|---|---|---|---|---|---|")
    pipes = [p for p in ("std", "est", "estl") if any(k.endswith("|" + p) for r in R for k in r["scenarios"])]
    for scen in ("nominal", "offsets", "links", "both"):
        for s in d["sigmas"]:
            for pipe in pipes:
                key = f"{scen}|{s}|{pipe}"
                rows = [r["scenarios"][key] for r in R if key in r["scenarios"] and "error" not in r["scenarios"][key]]
                cells = []
                for m in ("calib", "fk1", "pnp_A"):
                    v = [x for r in rows for k in ("land_z0", "land_z30") for x in r.get(m, {}).get(k, [])]
                    st = stats(v)
                    cells.append(fmt(st))
                    summary.setdefault("kin", {}).setdefault(key, {})[m] = st
                # est: against the raw truth offsets (as before); estl: against the identifiable equivalent.
                oe = np.abs(np.array([r["offset_err_equiv_deg" if pipe == "estl" else "offset_err_deg"] for r in rows]))
                off = (
                    " / ".join(f"{np.median(oe[:, j]):.3f}, {np.percentile(oe[:, j], 95):.3f}" for j in range(3))
                    if pipe != "std"
                    else "-"
                )
                summary["kin"][key]["offset_abs_err_deg_median"] = np.median(oe, 0).tolist()
                summary["kin"][key]["offset_abs_err_deg_p95"] = np.percentile(oe, 95, 0).tolist()
                if pipe == "estl":
                    le = np.abs(np.array([r["link_err_mm"] for r in rows]))
                    summary["kin"][key]["link_abs_err_mm_median"] = np.median(le, 0).tolist()
                    summary["kin"][key]["link_abs_err_mm_p95"] = np.percentile(le, 95, 0).tolist()
                L.append(f"| {scen} | {s}° | {pipe} | " + " | ".join(cells) + f" | {off} |")
    L.append("")
    if "estl" in pipes:
        from .calibrate import IDENTIFIABLE_LINK_PARAMS

        names = [
            f"{('base', '', 'link2', 'link3', 'link4', 'link5')[b]}_{'xyz'[a]}" for b, a in IDENTIFIABLE_LINK_PARAMS
        ]
        eq = [r["equivalent"][sc] for r in R for sc in ("links", "both") if sc in r.get("equivalent", {})]
        spread = np.abs(np.array([[e["link_dpos_mm"][b][a] for b, a in IDENTIFIABLE_LINK_PARAMS] for e in eq]))
        resid = max(e["fit_residual_m"] for r in R for e in r.get("equivalent", {}).values())
        L.append(
            "### Link-position recovery (`estl`), |estimate - identifiable equivalent of the truth|, mm, median / p95"
        )
        L.append("")
        L.append(
            f"The identifiable equivalent reproduces the true camera poses to {resid:.1e} m (max over seeds and "
            "scenarios). Its own size (|value|, median / p95 over seeds, links and both scenarios): "
            + ", ".join(
                f"{n} {np.median(spread[:, j]):.2f} / {np.percentile(spread[:, j], 95):.2f}"
                for j, n in enumerate(names)
            )
            + "."
        )
        L.append("")
        L.append("| truth | joint σ | " + " | ".join(names) + " |")
        L.append("|---|---|" + "---|" * len(names))
        for scen in ("nominal", "offsets", "links", "both"):
            for s in d["sigmas"]:
                k = summary["kin"].get(f"{scen}|{s}|estl", {})
                if "link_abs_err_mm_median" not in k:
                    continue
                L.append(
                    f"| {scen} | {s}° | "
                    + " | ".join(
                        f"{m:.2f} / {p:.2f}"
                        for m, p in zip(k["link_abs_err_mm_median"], k["link_abs_err_mm_p95"], strict=True)
                    )
                    + " |"
                )
        L.append("")


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--reloc", type=Path, default=Path("out/grasp_reloc_raw.json"))
    ap.add_argument("--kin", type=Path, default=Path("out/grasp_kin_raw.json"))
    ap.add_argument("--out", type=Path, default=Path("out/grasp_report.md"))
    args = ap.parse_args()
    L: list[str] = []
    summary: dict = {}
    if args.reloc.exists():
        L.append("## Grasp-time re-localisation (`evaluate_grasp --experiment reloc`)")
        L.append("")
        reloc_tables(json.loads(args.reloc.read_text()), L, summary)
    if args.kin.exists():
        L.append("## Systematic arm errors (`evaluate_grasp --experiment kin`)")
        L.append("")
        kin_tables(json.loads(args.kin.read_text()), L, summary)
    text = "\n".join(L)
    args.out.write_text(text)
    args.out.with_name("grasp_summary.json").write_text(json.dumps(summary, indent=1))
    print(text)


if __name__ == "__main__":
    main()
