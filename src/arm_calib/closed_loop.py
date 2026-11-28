"""Closed-loop final approach in simulation: look, correct, look again.

The grasp so far was open loop: estimate the target, compute joint angles with the calibrated model, move. Even with
a perfect target estimate the move itself misses, because the servos do not put the links exactly where they are
commanded. Here the move is simulated, and the wrist camera is used to correct it:

  1. At a held-out working pose the camera sees the target (one pixel, known plane height) and board A.
     The target is located in the world by one of: FK of one joint reading (``fk1``), FK of the mean of 16 readings
     (``avg16``), or PnP on board A (``pnp``, the re-localisation of ``arm_calib.relocalize``).
  2. The arm is commanded (inverse kinematics of the calibrated model, tool vertical) to a stand-off pose h above
     the target (h = 40 mm, or h = 0: the grasp pose itself). The wrist roll is the one that keeps the most of
     board A in view there, predicted from the calibration alone (the tool tip is on the roll axis).
  3. Look: render the true camera image at the pose the arm really reached, detect board A (corners hidden by the
     object, within 40 mm of the target, removed), PnP -> tool pose, and re-locate the target if it is in view.
     If |desired - measured| > tol, command a correction (difference of two IKs of the calibrated model). Repeat up
     to N looks. A PnP failure skips the correction (counted).
  4. If h > 0, descend by the model's IK difference (one more open-loop move).

Score: distance between the true tool-centre point after the last move and the true target, mm. N = 0 is the
open-loop baseline (for ``pnp``: one-shot re-localisation). Branches k = 0..N are simulated from the same run: after
k looks the arm stops looking and finishes (descent), with independent random draws.

Servo model (per joint, every move; ``ServoModel``):
  * the command is rounded to the servo resolution (12-bit encoder, 4096 steps per turn = 0.088 deg);
  * the encoder settles within +-1 step of the command (deadband, uniform) -- visible in the readings;
  * a hidden per-visit error e between the encoder and the true link angle (backlash, compliance, gear play),
    which the readings do NOT show; variance = half of sigma^2;
  * read-out jitter on every reading, variance = the other half of sigma^2 (so one reading has total error sigma
    against the true angle, as in ``evaluate_grasp``);
  * how e changes between moves is unknown for the real arm, so three models bracket it:
      independent  e is redrawn on every move (worst case for a closed loop),
      size         e_new = rho e_old + sqrt(1 - rho^2) n, rho = exp(-|move| / 1 deg): small corrections keep most
                   of the error state, large moves redraw it,
      persistent   e is drawn once per approach and kept (a slowly varying error; best case).
The controller never reads the truth: it uses joint readings, its own commands, the calibration, the rendered
image and the target pixel.

    uv run python -m arm_calib.closed_loop --first-seed 20 --seeds 20   # reported held-out seeds 20-39
    uv run python -m arm_calib.closed_loop --report            # -> out/closed_loop_{report.md,summary.json}
"""

from __future__ import annotations

import copy
import json
import math
import multiprocessing as mp
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from .calibrate import IDENTIFIABLE_LINK_PARAMS, OBSERVABLE_OFFSET_JOINTS, Calibration, backproject_from_camera
from .detect import BoardDetection, detect
from .evaluate import PIXEL_NOISE, heldout_points
from .evaluate_grasp import calibrate_noisy, ik_vertical, keep_corners, noisy, render_detect
from .geometry import fk_link5
from .relocalize import camera_from_boards, tcp_position, tool_pose
from .scene import Truth, WristCamRenderer, random_kinematics, random_truth

STEP_RAD = 2 * math.pi / 4096  # 12-bit servo encoder: command and read-out resolution
SIGMAS = (0.1, 0.2, 0.3, 0.5, 0.7)
PERSISTENCE = ("independent", "size", "persistent")
STANDOFFS_M = (0.04, 0.0)
N_LOOKS = 3
TOL_MM = 0.5  # frozen on dev seeds 100-102 (see --dev); not tuned on the reported seeds
OBJECT_RADIUS_M = 0.04  # the object at the target hides board corners within this xy radius
SIZE_LAMBDA_RAD = math.radians(1.0)
TARGET_BOX = ((0.17, 0.28), (-0.06, 0.06))
# nominal: the arm is roarm-mcp's model, standard calibration. both: +-2 deg zero offsets and +-1 mm link errors,
# calibrated with the optional offset and link-length estimation (the standard calibration leaves a hand-eye bias
# that no eye-in-hand loop can see, because the loop measures the camera and infers the tool through the hand-eye).
SCENARIOS = ("nominal", "both")
ALL_SCENARIOS = (*SCENARIOS, "both_std")  # both_std: systematic errors with the standard calibration (control)


@dataclass
class ServoModel:
    sigma_rad: float
    persistence: str = "independent"
    deadband_steps: float = 1.0
    hidden_frac: float = 0.5

    @property
    def s_hidden(self) -> float:
        return self.sigma_rad * math.sqrt(self.hidden_frac)

    @property
    def s_jitter(self) -> float:
        return self.sigma_rad * math.sqrt(1 - self.hidden_frac)


@dataclass
class SimArm:
    """The simulated arm: command -> encoder position -> true link angle (reading space; truth.kin adds the
    systematic errors)."""

    servo: ServoModel
    rng: np.random.Generator
    q_cmd: np.ndarray = field(default_factory=lambda: np.zeros(5))
    q_enc: np.ndarray = field(default_factory=lambda: np.zeros(5))
    e: np.ndarray | None = None
    moves: int = 0

    def move(self, q_cmd: np.ndarray) -> None:
        s = self.servo
        qc = np.round(np.asarray(q_cmd, np.float64)[:5] / STEP_RAD) * STEP_RAD
        delta = qc - self.q_cmd
        self.q_cmd = qc
        self.q_enc = qc + self.rng.uniform(-1, 1, 5) * s.deadband_steps * STEP_RAD
        fresh = self.rng.normal(0, s.s_hidden, 5)
        if self.e is None or s.persistence == "independent":
            self.e = fresh
        elif s.persistence == "size":
            rho = np.exp(-np.abs(delta) / SIZE_LAMBDA_RAD)
            self.e = rho * self.e + np.sqrt(1 - rho**2) * fresh
        elif s.persistence != "persistent":
            raise ValueError(s.persistence)
        self.moves += 1

    @property
    def q_true(self) -> np.ndarray:
        assert self.e is not None
        return self.q_enc + self.e

    def read(self, n: int = 1) -> np.ndarray:
        r = self.q_enc + self.rng.normal(0, self.servo.s_jitter, (n, 5))
        return np.round(r / STEP_RAD).mean(0) * STEP_RAD  # readings are quantised too


def tcp_true(arm: SimArm, truth: Truth) -> np.ndarray:
    return tcp_position(fk_link5(arm.q_true, truth.kin))


def target_pixel(truth: Truth, arm: SimArm, P: np.ndarray, rng: np.random.Generator) -> np.ndarray | None:
    """Observed pixel of the target (true projection + 0.5 px), or None if it is not in the image."""
    T_cw = np.linalg.inv(fk_link5(arm.q_true, truth.kin) @ truth.T_l5_cam)
    Pc = T_cw[:3, :3] @ P + T_cw[:3, 3]
    if Pc[2] < 0.03:
        return None
    px, _ = cv2.projectPoints(Pc.reshape(1, 3), np.zeros(3), np.zeros(3), truth.K, truth.dist)
    px = px.reshape(2)
    if not (0 <= px[0] < truth.W and 0 <= px[1] < truth.H):
        return None
    return px + rng.normal(0, PIXEL_NOISE, 2)


def look(
    renderer: WristCamRenderer,
    truth: Truth,
    arm: SimArm,
    cal: Calibration,
    P_true: np.ndarray,
    rng: np.random.Generator,
) -> tuple[np.ndarray | None, list[BoardDetection]]:
    """Render at the true pose, detect, add corner noise, remove corners under the object. Returns (camera pose
    from PnP or None, detections)."""
    dets = noisy(detect(renderer.render(arm.q_true, rng)), rng, PIXEL_NOISE, ("A",))
    dets = keep_corners(dets, truth, lambda W, _P: np.linalg.norm(W[:, :2] - P_true[:2], axis=1) > OBJECT_RADIUS_M)
    guess = cal.fk(arm.read()) @ cal.T_l5_cam
    T_wc, _ = camera_from_boards(dets, cal, guess)
    return T_wc, dets


def ik(P: np.ndarray, cal: Calibration) -> np.ndarray:
    q, err = ik_vertical(P, cal.kinematics())
    if err > 1e-6:
        raise RuntimeError(f"IK failed at {P} (residual {err:.1e})")
    return q


ROLL_CANDIDATES = np.radians(np.arange(-150.0, 151.0, 30.0))


def predicted_corners(q: np.ndarray, cal: Calibration, P_hat: np.ndarray, margin_px: float = 20.0) -> int:
    """Board-A corners the calibrated model expects in view at q, outside the object around P_hat."""
    from .boards import corners_3d

    T = cal.boards["A"]
    W = (T[:3, :3] @ corners_3d("A").T).T + T[:3, 3]
    W = W[np.linalg.norm(W[:, :2] - P_hat[:2], axis=1) > OBJECT_RADIUS_M]
    T_cw = np.linalg.inv(cal.fk(q) @ cal.T_l5_cam)
    Pc = (T_cw[:3, :3] @ W.T).T + T_cw[:3, 3]
    Pc = Pc[Pc[:, 2] > 0.03]
    if not len(Pc):
        return 0
    px, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), cal.K, cal.dist)
    px = px.reshape(-1, 2)
    W_img, H_img = 2 * cal.K[0, 2], 2 * cal.K[1, 2]
    return int(
        np.sum(
            (px[:, 0] > margin_px)
            & (px[:, 0] < W_img - margin_px)
            & (px[:, 1] > margin_px)
            & (px[:, 1] < H_img - margin_px)
        )
    )


def choose_roll(cal: Calibration, P_hat: np.ndarray, h: float) -> float:
    """Wrist roll for the approach that keeps the most of board A in view at the stand-off (from the calibration
    only). The TCP is on the roll axis, so the roll does not move the tool tip."""
    q = ik(P_hat + [0, 0, h], cal)
    best = max(ROLL_CANDIDATES, key=lambda r: (predicted_corners(np.r_[q[:4], r], cal, P_hat), -abs(r)))
    return float(best)


def finish(arm: SimArm, cal: Calibration, P_hat: np.ndarray, h: float) -> None:
    """Descent from the stand-off by the model's IK difference (no move when h = 0)."""
    if h > 0:
        arm.move(arm.q_cmd + ik(P_hat, cal) - ik(P_hat + [0, 0, h], cal))


def approach(
    renderer: WristCamRenderer,
    truth: Truth,
    cal: Calibration,
    arm: SimArm,
    P_true: np.ndarray,
    z_t: float,
    P_hat: np.ndarray,
    h: float,
    n_looks: int,
    tol_mm: float,
    rng: np.random.Generator,
) -> dict:
    """Run one approach from the look pose. Returns final errors for k = 0..n_looks looks, looks used, failures."""
    roll = choose_roll(cal, P_hat, h)
    arm.move(np.r_[ik(P_hat + [0, 0, h], cal)[:4], roll])
    finals, xy, used, fails, stopped = [], [], 0, 0, False
    for k in range(n_looks + 1):
        # Branch: stop looking now and finish.
        b = copy.deepcopy(arm)
        b.rng = np.random.default_rng(rng.integers(2**63))
        finish(b, cal, P_hat, h)
        d = tcp_true(b, truth) - P_true
        finals.append(1000 * float(np.linalg.norm(d)))
        xy.append(1000 * float(np.linalg.norm(d[:2])))
        if k == n_looks:
            break
        if stopped:
            continue
        T_wc, _ = look(renderer, truth, arm, cal, P_true, rng)
        used += 1
        if T_wc is None:
            fails += 1
            continue
        px = target_pixel(truth, arm, P_true, rng)
        if px is not None:
            P_hat = backproject_from_camera(px.reshape(1, 2), T_wc, cal, z_t)[0]
        tcp_hat = tcp_position(tool_pose(T_wc, cal))
        r = P_hat + [0, 0, h] - tcp_hat
        if 1000 * np.linalg.norm(r) < tol_mm:
            stopped = True
            continue
        try:
            arm.move(arm.q_cmd + ik(P_hat + [0, 0, h], cal) - ik(tcp_hat, cal))
        except RuntimeError:  # implausible PnP pose: skip this correction (counted with the PnP failures)
            fails += 1
    return {"err": finals, "err_xy": xy, "looks": used, "pnp_fail": fails}


def initial_estimates(
    renderer: WristCamRenderer,
    truth: Truth,
    cal: Calibration,
    arm: SimArm,
    P_true: np.ndarray,
    z_t: float,
    rng: np.random.Generator,
) -> dict[str, np.ndarray | None] | None:
    px = target_pixel(truth, arm, P_true, rng)
    if px is None:  # the arm did not reach the look pose exactly and the target left the image
        return None
    out: dict[str, np.ndarray | None] = {}
    for name, q in (("fk1", arm.read(1)), ("avg16", arm.read(16))):
        out[name] = backproject_from_camera(px.reshape(1, 2), cal.fk(q) @ cal.T_l5_cam, cal, z_t)[0]
    T_wc, _ = look(renderer, truth, arm, cal, P_true, rng)
    out["pnp"] = None if T_wc is None else backproject_from_camera(px.reshape(1, 2), T_wc, cal, z_t)[0]
    return out


def pick_targets(truth: Truth, q_eval: list[np.ndarray], repeats: int, rng: np.random.Generator) -> list:
    """[(pose index, true target (3,), plane height)] -- held-out points visible from the look pose (at least
    40 px inside the image), on board A."""
    held = heldout_points(truth, q_eval, rng)
    out = []
    for k in range(len(q_eval)):
        cand = [
            (P, h)
            for kk, h, Ps, px in held
            if kk == k
            for P, u in zip(Ps, px, strict=True)
            if TARGET_BOX[0][0] <= P[0] <= TARGET_BOX[0][1]
            and TARGET_BOX[1][0] <= P[1] <= TARGET_BOX[1][1]
            and 40 <= u[0] < truth.W - 40
            and 40 <= u[1] < truth.H - 40
        ]
        for _ in range(repeats):
            if cand:
                P, h = cand[rng.integers(len(cand))]
                out.append((k, np.asarray(P, np.float64), float(h)))
    return out


def run_seed(args: tuple) -> dict:
    seed, plan_q, eval_q, sigmas, scenarios, repeats, tols = args
    t0 = time.time()
    base = random_truth(np.random.default_rng(1000 + seed))  # same truth per seed as the other experiments
    kfull = random_kinematics(np.random.default_rng([seed, 2000]))
    q_eval = [np.asarray(q) for q in eval_q]
    out: dict = {"seed": seed, "cells": {}}
    for scen in scenarios:
        truth = copy.copy(base)
        truth.kin = None if scen == "nominal" else kfull
        dets = render_detect(truth, plan_q, np.random.default_rng([seed, 5]))
        renderer = WristCamRenderer(truth)
        targets = pick_targets(truth, q_eval, repeats, np.random.default_rng([seed, 77]))
        for sig in sigmas:
            key = f"{scen}|{sig}"
            try:
                est = (
                    ((), ())
                    if scen in ("nominal", "both_std")
                    else (OBSERVABLE_OFFSET_JOINTS, IDENTIFIABLE_LINK_PARAMS)
                )
                cal = calibrate_noisy(truth, plan_q, dets, sig, [seed, 40, int(round(sig * 100))], *est)
            except Exception as e:  # recorded, never hidden
                out["cells"][key] = {"error": repr(e)}
                continue
            rng = np.random.default_rng([seed, 9, int(round(sig * 100)), ALL_SCENARIOS.index(scen)])
            cell: dict = {}
            for k, P_true, z_t in targets:
                for pers in PERSISTENCE:
                    arm = SimArm(ServoModel(math.radians(sig), pers), np.random.default_rng(rng.integers(2**63)))
                    arm.move(q_eval[k])
                    est = initial_estimates(renderer, truth, cal, arm, P_true, z_t, rng)
                    if est is None:
                        cell.setdefault("target_not_in_view", {}).setdefault("n", []).append(1)
                        continue
                    for h in STANDOFFS_M:
                        for tol in tols:
                            for start in ("fk1", "avg16", "pnp"):
                                P_hat = est[start]
                                name = f"{pers}|{h:g}|{tol:g}|{start}"
                                if P_hat is None:
                                    cell.setdefault(name, {}).setdefault("start_fail", []).append(1)
                                    continue
                                n = N_LOOKS if start == "pnp" else 0  # open-loop baselines: no looks
                                a = approach(
                                    renderer,
                                    truth,
                                    cal,
                                    copy.deepcopy(arm),
                                    P_true,
                                    z_t,
                                    P_hat.copy(),
                                    h,
                                    n,
                                    tol,
                                    np.random.default_rng(rng.integers(2**63)),
                                )
                                c = cell.setdefault(name, {})
                                for kk, (e, exy) in enumerate(zip(a["err"], a["err_xy"], strict=True)):
                                    c.setdefault(f"err_k{kk}", []).append(round(e, 4))
                                    c.setdefault(f"errxy_k{kk}", []).append(round(exy, 4))
                                c.setdefault("looks", []).append(a["looks"])
                                c.setdefault("pnp_fail", []).append(a["pnp_fail"])
            out["cells"][key] = cell
        renderer.close()
    out["n_targets"] = len(targets)
    out["seconds"] = time.time() - t0
    return out


# ---------------------------------------------------------------------------------------------------- report
def _mp(v: list[float]) -> str:
    return f"{np.median(v):.2f} / {np.percentile(v, 95):.2f}" if len(v) else "-"


def summarize(raw: dict, n_boot: int = 1000) -> dict:
    """Pool seeds: {scenario|sigma|persistence|h|tol|start: {err_kN: [median, p95, n, p95 lo, p95 hi]}}, with a 95 %
    bootstrap interval of the p95 over seeds (seeds resampled with replacement), the mean number of looks and the
    PnP failure rate per look."""
    per_seed: dict = {}
    errors, not_in_view = 0, {}
    for r in raw["results"]:
        for key, cell in r["cells"].items():
            if "error" in cell:
                errors += 1
                continue
            for name, c in cell.items():
                if name == "target_not_in_view":
                    not_in_view[key] = not_in_view.get(key, 0) + len(c["n"])
                    continue
                d = per_seed.setdefault(f"{key}|{name}", {})
                for m, v in c.items():
                    d.setdefault(m, []).append(np.asarray(v, float))
    rng = np.random.default_rng(0)
    out: dict = {
        "meta": {k: raw[k] for k in raw if k != "results"},
        "failed_calibrations": errors,
        "targets_not_in_view_at_look_pose": not_in_view,
        "cells": {},
    }
    for key, d in per_seed.items():
        s: dict = {}
        for m, seeds in d.items():
            if not m.startswith("err"):
                continue
            v = np.concatenate(seeds)
            boot = [
                np.percentile(np.concatenate([seeds[i] for i in rng.integers(len(seeds), size=len(seeds))]), 95)
                for _ in range(n_boot)
            ]
            s[m] = [
                round(float(np.median(v)), 3),
                round(float(np.percentile(v, 95)), 3),
                int(v.size),
                round(float(np.percentile(boot, 2.5)), 3),
                round(float(np.percentile(boot, 97.5)), 3),
            ]
        looks = np.concatenate(d.get("looks", [np.zeros(1)]))
        fails = np.concatenate(d.get("pnp_fail", [np.zeros(1)]))
        s["looks_mean"] = round(float(looks.mean()), 3)
        s["pnp_fail"] = int(fails.sum())
        s["pnp_fail_rate"] = round(float(fails.sum() / max(looks.sum(), 1)), 4)
        s["start_fail"] = int(sum(x.sum() for x in d.get("start_fail", [])))
        out["cells"][key] = s
    return out


def _cell(c: dict | None, k: int) -> str:
    if c is None or f"err_k{k}" not in c:
        return "-"
    m, p, _, lo, hi = c[f"err_k{k}"]
    return f"{m:.2f} / {p:.2f} [{lo:.1f}–{hi:.1f}]"


def markdown(summary: dict) -> str:
    meta = summary["meta"]
    sig = meta["sigmas"]
    tol = meta["tols"][0]
    nl = meta["n_looks"]
    C = summary["cells"]
    niv = summary.get("targets_not_in_view_at_look_pose", {})
    L = [
        "## Closed-loop final approach (`arm_calib.closed_loop`)",
        "",
        f"Seeds {meta['seeds']}; per (seed, σ) {meta['n_targets_per_cell']} targets (held-out look poses x "
        f"{meta['repeats']}), each run under every servo error model; failed calibrations: "
        f"{summary['failed_calibrations']}; targets that left the image at the look pose (dropped from every row): "
        f"{sum(niv.values())}. Stop tolerance {tol} mm, up to {nl} looks. Final tool-centre point vs. true target, "
        "3D, mm: median / p95 [95 % bootstrap interval of the p95 over seeds] (simulation).",
        "",
    ]
    for scen in meta["scenarios"]:
        cal = "standard calibration" if scen != "both" else "calibration with offset and link estimation"
        truth = "nominal arm" if scen == "nominal" else "±2° zero offsets and ±1 mm link errors"
        for h in meta["standoffs_m"]:
            L += [
                f"### {truth}, {cal}, stand-off h = {1000 * h:g} mm",
                "",
                "| servo error model | method | " + " | ".join(f"σ {s}°" for s in sig) + " |",
                "|---|---|" + "---|" * len(sig),
            ]
            for pers in PERSISTENCE:
                rows = [
                    ("open loop, target from 1 reading", "fk1", 0),
                    ("open loop, target from mean of 16", "avg16", 0),
                    ("one-shot re-localisation (PnP)", "pnp", 0),
                ] + [(f"closed loop, {k} look{'s' if k > 1 else ''}", "pnp", k) for k in range(1, nl + 1)]
                for label, start, k in rows:
                    cells = [_cell(C.get(f"{scen}|{s}|{pers}|{h:g}|{tol:g}|{start}"), k) for s in sig]
                    L.append(f"| {pers} | {label} | " + " | ".join(cells) + " |")
            L.append("")
            info = []
            for pers in PERSISTENCE:
                cs = [C.get(f"{scen}|{s}|{pers}|{h:g}|{tol:g}|pnp") for s in sig]
                info.append(
                    pers
                    + ": "
                    + ", ".join(
                        f"σ {s}° {c['looks_mean']:.2f} looks, {100 * c['pnp_fail_rate']:.1f} % failed"
                        for s, c in zip(sig, cs, strict=True)
                        if c
                    )
                )
            n = [C.get(f"{scen}|{s}|independent|{h:g}|{tol:g}|pnp", {}).get("err_k0", [0, 0, 0])[2] for s in sig]
            sf = sum(C[k]["start_fail"] for k in C if k.startswith(f"{scen}|") and f"|{h:g}|" in k)
            L += [
                f"n per cell: {', '.join(str(x) for x in n)}. Initial PnP failures (target dropped from the PnP rows): "
                f"{sf}. Looks used and PnP failures per look (failure = no correction at that look): "
                + "; ".join(info)
                + ".",
                "",
            ]
    L += [
        f"### Where p95 < 3 mm is reached (upper end of the 95 % interval < 3 mm), one-shot / closed loop ({nl} looks)",
        "",
        "| truth | stand-off | servo error model | " + " | ".join(f"σ {s}°" for s in sig) + " |",
        "|---|---|---|" + "---|" * len(sig),
    ]
    for scen in meta["scenarios"]:
        for h in meta["standoffs_m"]:
            for pers in PERSISTENCE:
                row = []
                for s in sig:
                    c = C.get(f"{scen}|{s}|{pers}|{h:g}|{tol:g}|pnp")
                    yn = ["yes" if c and c[f"err_k{k}"][4] < 3.0 else "no" for k in (0, nl)]
                    row.append(" / ".join(yn))
                L.append(f"| {scen} | {1000 * h:g} mm | {pers} | " + " | ".join(row) + " |")
    L.append("")
    return "\n".join(L)


def main() -> None:
    import argparse

    from .plan import eval_poses

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan", type=Path, default=Path("out/capture_plan.json"))
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--repeats", type=int, default=2, help="targets per held-out look pose")
    ap.add_argument("--workers", type=int, default=max(1, (mp.cpu_count() or 2) - 2))
    ap.add_argument("--tols", type=float, nargs="+", default=[TOL_MM])
    ap.add_argument("--sigmas", type=float, nargs="+", default=list(SIGMAS))
    ap.add_argument("--scenarios", nargs="+", default=list(SCENARIOS), choices=ALL_SCENARIOS)
    ap.add_argument("--dev", action="store_true", help="tolerance study on dev seeds 100-102 (sigma 0.3, nominal)")
    ap.add_argument("--out", type=Path, default=Path("out/closed_loop_raw.json"))
    ap.add_argument("--report", action="store_true", help="summarise --out into the report files and exit")
    args = ap.parse_args()
    if args.report:
        raw = json.loads(args.out.read_text())
        summary = summarize(raw)
        stem = args.out.name.replace("_raw.json", "")
        (args.out.parent / f"{stem}_summary.json").write_text(json.dumps(summary, indent=1))
        (args.out.parent / f"{stem}_report.md").write_text(markdown(summary) + "\n")
        print(markdown(summary))
        return
    if args.dev:
        args.first_seed, args.seeds, args.tols, args.sigmas, args.scenarios = (
            100,
            3,
            [0.25, 0.5, 1.0],
            [0.3],
            ["nominal"],
        )
        if args.out == Path("out/closed_loop_raw.json"):
            args.out = Path("out/closed_loop_dev_raw.json")
    plan = json.loads(args.plan.read_text())
    plan_q = [p["joints_rad"] for p in plan["poses"]]
    eval_q = [q.tolist() for q in eval_poses()]
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    jobs = [
        (s, plan_q, eval_q, tuple(args.sigmas), tuple(args.scenarios), args.repeats, tuple(args.tols)) for s in seeds
    ]
    results = []
    t0 = time.time()
    with mp.get_context("spawn").Pool(min(args.workers, len(jobs))) as pool:
        for res in pool.imap_unordered(run_seed, jobs):
            results.append(res)
            print(f"seed {res['seed']} done in {res['seconds']:.0f}s ({len(results)}/{len(jobs)})", flush=True)
    results.sort(key=lambda r: r["seed"])
    meta = {
        "seeds": f"{args.first_seed}-{args.first_seed + args.seeds - 1}",
        "sigmas": list(args.sigmas),
        "scenarios": list(args.scenarios),
        "standoffs_m": list(STANDOFFS_M),
        "tols": list(args.tols),
        "n_looks": N_LOOKS,
        "repeats": args.repeats,
        "persistence": list(PERSISTENCE),
        "n_targets_per_cell": results[0].get("n_targets"),
        "object_radius_m": OBJECT_RADIUS_M,
        "step_rad": STEP_RAD,
        "wall_seconds": round(time.time() - t0, 1),
        "workers": args.workers,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({**meta, "results": results}, default=float))
    print(f"wrote {args.out} in {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
