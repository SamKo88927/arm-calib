"""Figures for TECH_REPORT.md, from the small committed summaries in out/ (not from the large raw files).

    uv run --group figures python scripts/make_figures.py        # -> docs/figures/*.png

Inputs: out/eval_summary.json, out/grasp_summary.json, out/closed_loop_summary.json, out/identifiability.json.
The example frame is rendered fresh (seed 3, plan pose 0) with the simulator.
"""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

OUT = Path("docs/figures")
# Categorical slots in fixed order (validated for colour-vision deficiency); every series also has its own marker.
C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#6250d6"]
M = ["o", "s", "^", "D", "v", "P"]
INK, MUTED = "#0b0b0b", "#52514e"

plt.rcParams.update(
    {
        "figure.dpi": 150,
        "font.size": 9,
        "axes.edgecolor": MUTED,
        "axes.labelcolor": INK,
        "axes.grid": True,
        "grid.color": "#e4e3df",
        "grid.linewidth": 0.6,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "legend.frameon": False,
        "lines.linewidth": 2,
        "lines.markersize": 5,
    }
)


def target_line(ax: plt.Axes, y: float = 3.0) -> None:
    ax.axhline(y, color=MUTED, lw=1, ls="--", zorder=0)
    ax.text(ax.get_xlim()[1], y, "3 mm ", va="bottom", ha="right", color=MUTED, fontsize=8)


def fig_reloc(g: dict) -> None:
    """Target-location error at the query pose vs joint noise: FK of readings vs re-localisation."""
    r = g["reloc"]
    rows = [
        ("fk1", "FK, 1 reading"),
        ("avg16", "FK, mean of 16 (pure jitter)"),
        ("mixed16", "FK, mean of 16 (half per-visit)"),
        ("pnp_A", "PnP on board A"),
        ("pnp_A_patch", "PnP, 72 mm patch of A"),
        ("calib", "exact joints (calibration only)"),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.0), sharex=True)
    for ax, q, title in ((axes[0], 0, "median"), (axes[1], 1, "95th percentile")):
        for i, (m, lab) in enumerate(rows):
            d = r[m]["z0"]
            s = sorted(d, key=float)
            ax.plot([float(x) for x in s], [d[x][q] for x in s], marker=M[i], color=C[i], label=lab)
        ax.set_title(title, color=INK)
        ax.set_xlabel("joint noise σ per joint (deg)")
        ax.set_ylim(bottom=0)
        target_line(ax)
    axes[0].set_ylabel("target location error (mm)")
    axes[1].legend(loc="upper left", fontsize=7.5)
    fig.suptitle("Where is the target? Error of a table point at the query pose (simulation, 20 seeds)", fontsize=9)
    fig.tight_layout()
    fig.savefig(OUT / "reloc_vs_joint_noise.png")
    plt.close(fig)


def fig_closed_loop(cl: dict) -> None:
    """Final tool-vs-target error (p95) vs joint noise, three servo-error models, two stand-off heights."""
    meta, cells = cl["meta"], cl["cells"]
    sig, tol, nl = meta["sigmas"], meta["tols"][0], meta["n_looks"]
    rows = [
        ("fk1", 0, "open loop, target from 1 reading"),
        ("avg16", 0, "open loop, target from mean of 16"),
        ("pnp", 0, "one-shot re-localisation (PnP)"),
        ("pnp", nl, f"closed loop, up to {nl} looks"),
    ]
    models = meta["persistence"]
    ymax = 1.05 * max(
        cells[f"nominal|{s}|{p}|{h:g}|{tol:g}|{st}"][f"err_k{k}"][1]
        for s in sig
        for p in models
        for h in meta["standoffs_m"]
        for st, k, _ in rows
    )
    fig, axes = plt.subplots(2, len(models), figsize=(8.4, 5.2), sharex=True, sharey=True)
    for r, h in enumerate(meta["standoffs_m"]):
        for c, pers in enumerate(models):
            ax = axes[r, c]
            for i, (start, k, lab) in enumerate(rows):
                y = [cells[f"nominal|{s}|{pers}|{h:g}|{tol:g}|{start}"][f"err_k{k}"][1] for s in sig]
                ax.plot(sig, y, marker=M[i], color=C[i], label=lab)
            ax.set_title(f"{pers} error, stand-off {1000 * h:g} mm", color=INK, fontsize=8.5)
            ax.set_ylim(0, ymax)
            target_line(ax)
            if r == 1:
                ax.set_xlabel("joint noise σ per joint (deg)")
    fig.supylabel("final TCP-to-target error, p95 (mm)", fontsize=9)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=2, fontsize=7.5)
    fig.suptitle(
        "Getting the tool there: final error after the move (nominal arm, 20 held-out seeds, simulation)", fontsize=9
    )
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(OUT / "closed_loop_vs_joint_noise.png")
    plt.close(fig)


def fig_looks(cl: dict, sigma: float = 0.3) -> None:
    """Final error vs number of looks at one noise level."""
    meta, cells = cl["meta"], cl["cells"]
    tol, nl = meta["tols"][0], meta["n_looks"]
    ymax = 1.1 * max(
        cells[f"nominal|{sigma}|{p}|{h:g}|{tol:g}|pnp"][f"err_k{k}"][1]
        for p in meta["persistence"]
        for h in meta["standoffs_m"]
        for k in range(nl + 1)
    )
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.6), sharey=True)
    for ax, h in zip(axes, meta["standoffs_m"], strict=True):
        for i, pers in enumerate(meta["persistence"]):
            c = cells[f"nominal|{sigma}|{pers}|{h:g}|{tol:g}|pnp"]
            ks = list(range(nl + 1))
            ax.plot(ks, [c[f"err_k{k}"][1] for k in ks], marker=M[i], color=C[i], label=f"{pers}: p95")
            ax.plot(
                ks, [c[f"err_k{k}"][0] for k in ks], marker=M[i], color=C[i], ls=":", lw=1.5, label=f"{pers}: median"
            )
        ax.set_xticks(range(nl + 1))
        ax.set_xlabel("looks at the stand-off (0 = one-shot re-localisation)")
        ax.set_title(f"stand-off {1000 * h:g} mm", color=INK)
        ax.set_ylim(0, ymax)
        target_line(ax)
    axes[0].set_ylabel("final TCP-to-target error (mm)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, fontsize=7, loc="lower center", ncol=3)
    fig.subplots_adjust(bottom=0.32)
    fig.suptitle(f"Look, correct, look again: σ = {sigma}°, nominal arm (simulation)", fontsize=9)
    fig.tight_layout(rect=(0, 0.16, 1, 1))
    fig.savefig(OUT / "closed_loop_vs_looks.png")
    plt.close(fig)


def fig_systematic(cl: dict, control: dict | None, sigma: float = 0.3) -> None:
    """Closed loop with systematic arm errors in the truth (offsets ±2°, links ±1 mm)."""
    meta, cells = cl["meta"], cl["cells"]
    tol, nl = meta["tols"][0], meta["n_looks"]
    labels = meta["persistence"]
    series = [
        (cells, "nominal", 0, "nominal arm: one-shot PnP", C[0], ""),
        (cells, "nominal", nl, f"nominal arm: closed loop ({nl} looks)", C[0], "///"),
        (cells, "both", 0, "errors, offsets+links estimated: one-shot", C[1], ""),
        (cells, "both", nl, "errors, offsets+links estimated: closed loop", C[1], "///"),
    ]
    if control is not None:
        series += [
            (control["cells"], "both_std", 0, "errors, standard calibration: one-shot", C[2], ""),
            (control["cells"], "both_std", nl, "errors, standard calibration: closed loop", C[2], "///"),
        ]
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    x = np.arange(len(labels))
    w = 0.8 / len(series)
    for i, (cc, scen, k, lab, col, hatch) in enumerate(series):
        y = [cc[f"{scen}|{sigma}|{p}|0.04|{tol:g}|pnp"][f"err_k{k}"][1] for p in labels]
        ax.bar(x + (i - (len(series) - 1) / 2) * w, y, w * 0.9, color=col, hatch=hatch, label=lab, edgecolor="white")
    ax.set_xticks(x, labels)
    ax.set_ylabel("final TCP-to-target error, p95 (mm)")
    ax.set_xlabel("servo error model")
    ax.set_ylim(0, None)
    target_line(ax)
    ax.legend(fontsize=6.5, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    ax.set_title(
        f"±2° offsets and ±1 mm link errors in the truth, σ {sigma}°, stand-off 40 mm", color=INK, fontsize=8.5
    )
    fig.tight_layout()
    fig.savefig(OUT / "closed_loop_systematic.png")
    plt.close(fig)


def fig_calibration(ev: dict) -> None:
    cfg = ev["configs"]
    sig = sorted({float(k.split("|")[1]) for k in cfg if k.startswith("40|")})
    fig, ax = plt.subplots(figsize=(4.6, 3.0))
    for i, (key, lab) in enumerate(
        (
            ("e2e_z0", "end to end (noisy query joints)"),
            ("floor_z0", "true calibration, noisy query joints"),
            ("calib_z0", "calibration only (exact query joints)"),
        )
    ):
        ax.plot(sig, [cfg[f"40|{s}"][key][1] for s in sig], marker=M[i], color=C[i], label=lab)
    ax.set_xlabel("joint noise σ per joint (deg)")
    ax.set_ylabel("held-out table point error, p95 (mm)")
    ax.set_ylim(0, None)
    target_line(ax)
    ax.legend(fontsize=7, loc="upper left")
    ax.set_title("Calibration vs. query-time joint noise (40 poses)", color=INK, fontsize=8.5)
    fig.tight_layout()
    fig.savefig(OUT / "calibration_vs_joint_noise.png")
    plt.close(fig)


def fig_identifiability(ident: list[dict], g: dict) -> None:
    """Predicted 1-sigma of each identifiable kinematic parameter under different capture assumptions, and the
    measured recovery error of the link parameters."""
    variants = (
        ("prior_0.4deg", "0.4° joint corrections (pipeline)"),
        ("prior_0.1deg", "0.1° joint corrections"),
        ("prior_0.4deg_boards_known", "0.4°, board poses known"),
    )
    names = [n for n in ident[0]["predicted_sigma"]["prior_0.4deg"] if not n.startswith("offset")]
    fig, ax = plt.subplots(figsize=(6.0, 3.0))
    x = np.arange(len(names))
    w = 0.26
    for i, (v, lab) in enumerate(variants):
        vals = np.median([[r["predicted_sigma"][v][n] for n in names] for r in ident], 0)
        ax.bar(x + (i - 1) * w, vals, w * 0.92, color=C[i], label=lab, edgecolor="white")
    ax.axhline(1 / np.sqrt(3), color=MUTED, lw=1, ls="--")
    ax.text(
        len(names) - 0.5, 1 / np.sqrt(3), "spread of the ±1 mm truth", ha="right", va="bottom", color=MUTED, fontsize=7
    )
    ax.set_xticks(x, [n.replace("_", " ") for n in names])
    ax.set_ylabel("predicted 1σ (mm)")
    ax.set_title("Identifiable link parameters: predicted uncertainty (40 poses, 0.5 px)", color=INK, fontsize=8.5)
    ax.legend(fontsize=7, loc="upper left")
    fig.tight_layout()
    fig.savefig(OUT / "link_identifiability.png")
    plt.close(fig)


def fig_example_frame() -> None:
    import cv2

    from arm_calib.detect import detect
    from arm_calib.scene import WristCamRenderer, random_truth

    plan = json.loads(Path("out/capture_plan.json").read_text())
    truth = random_truth(np.random.default_rng(3))
    r = WristCamRenderer(truth)
    q = np.array(plan["poses"][0]["joints_rad"])
    img = r.render(q, np.random.default_rng(0))
    r.close()
    dets = detect(img)
    rgb = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)
    for i, d in enumerate(dets):
        col = tuple(int(C[i % len(C)][k : k + 2], 16) for k in (5, 3, 1))  # BGR from hex
        for u, v in d.corners:
            cv2.circle(rgb, (round(u), round(v)), 4, col[::-1], 2, cv2.LINE_AA)
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    ax.imshow(rgb)
    ax.set_axis_off()
    txt = ", ".join(f"board {d.board}: {len(d.ids)} corners" for d in dets)
    ax.set_title(
        f"Simulated wrist-camera frame (1280×720, distorted, blur + noise); detected ChArUco corners: {txt}",
        fontsize=7.5,
    )
    fig.tight_layout()
    fig.savefig(OUT / "example_frame.png")
    plt.close(fig)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    g = json.loads(Path("out/grasp_summary.json").read_text())
    cl = json.loads(Path("out/closed_loop_summary.json").read_text())
    fig_calibration(json.loads(Path("out/eval_summary.json").read_text()))
    fig_reloc(g)
    fig_closed_loop(cl)
    fig_looks(cl)
    ctrl = Path("out/closed_loop_control_summary.json")
    fig_systematic(cl, json.loads(ctrl.read_text()) if ctrl.exists() else None)
    fig_identifiability(json.loads(Path("out/identifiability.json").read_text()), g)
    fig_example_frame()
    print("wrote", ", ".join(sorted(p.name for p in OUT.glob("*.png"))))


if __name__ == "__main__":
    main()
