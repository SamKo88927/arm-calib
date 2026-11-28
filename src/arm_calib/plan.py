"""Capture-plan generator: safe arm poses that show the boards to the wrist camera from varied angles.

Safety checks for every pose (all with roarm_mcp, nothing is moved):
  * roarm_mcp Governor.check_joints: inside the joint limits minus the governor's margin;
  * roarm_mcp ArmModel.contacts: no self or table contact;
  * roarm_mcp ArmModel.table_clearance_mm >= 60 mm. NOTE: that value is capped at 63.1 mm by the base turret
    cylinder (it is on link1 and its bottom is 63.1 mm above the table at every pose), so we ALSO require
    >= 60 mm for every moving geom above the turret (link2 and beyond), the tool centre point and the camera pod;
  * camera pod (not in roarm_mcp's model): a sphere around the camera, inflated by the mount uncertainty, must keep
    >= 60 mm from the table, >= 60 mm from the drawer top under C4, and must not touch the turret/upper arm/forearm;
  * path: Governor.check_path from HOME (rest) to the pose, and from the previous pose in the list; every waypoint
    of those paths also gets the pod check (>= the governor's planning clearance, 18 mm).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
from roarm_mcp.model import GRIPPER_OPEN, HOME, build_mjcf
from roarm_mcp.safety import Governor, Refusal
from roarm_mcp.sim import ArmModel, interpolate

from .boards import corners_3d
from .geometry import fk_link5, inv, rot_angle_deg
from .scene import DRAWER_TOP_M, NOMINAL_BOARDS, Truth, _table_board, nominal_mount

MIN_CLEARANCE_MM = 60.0
POD_RADIUS_M = 0.025 + 0.010  # pod half-size + mount uncertainty
# Footprint of a drawer cabinet next to the arm (table layout sketch): x -40..159 mm, y -469..-171 mm.
DRAWER_XY = (np.array([0.0595, -0.320]), np.array([0.0995, 0.149]))  # centre, half size
TALL_DRAWER_M = 0.40  # stress test: poses still safe with a 400 mm column there do not depend on the drawer height


def nominal_truth(W: int = 1280, H: int = 720, hfov_deg: float = 60.0) -> Truth:
    fx = (W / 2) / math.tan(math.radians(hfov_deg) / 2)
    K = np.array([[fx, 0, (W - 1) / 2], [0, fx, (H - 1) / 2], [0, 0, 1.0]])
    boards = {n: _table_board(cx, cy, z, xa, n) for n, (cx, cy, z, xa) in NOMINAL_BOARDS.items()}
    return Truth(W, H, K, np.zeros(5), nominal_mount(), boards)


class SafetyModel:
    """roarm_mcp checks plus a camera-pod sphere and a drawer box (both only in this model)."""

    def __init__(self, drawer_top_m: float = DRAWER_TOP_M) -> None:
        self.arm = ArmModel()
        self.gov = Governor()
        pod_pos = nominal_mount()[:3, 3]
        xml = build_mjcf()
        c = np.r_[DRAWER_XY[0], drawer_top_m / 2]
        h = np.r_[DRAWER_XY[1], drawer_top_m / 2]
        xml = xml.replace(
            '<geom name="table"',
            f'<geom name="drawer" type="box" pos="{c[0]} {c[1]} {c[2]}" size="{h[0]} {h[1]} {h[2]}" contype="0" '
            f'conaffinity="0" group="3"/>\n    <geom name="table"',
            1,
        )
        xml = xml.replace(
            '<site name="tcp"',
            f'<geom name="pod" type="sphere" size="{POD_RADIUS_M}" pos="{pod_pos[0]} {pod_pos[1]} {pod_pos[2]}" '
            f'contype="0" conaffinity="0" group="3"/>\n                <site name="tcp"',
            1,
        )
        self.m = mj.MjModel.from_xml_string(xml)
        self.d = mj.MjData(self.m)
        gid = lambda n: mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_GEOM, n)  # noqa: E731
        self.g_pod, self.g_table, self.g_drawer = gid("pod"), gid("table"), gid("drawer")
        self.g_upper = [gid(n) for n in ("upper_arm", "forearm", "wrist", "hand", "jaw")]
        self.g_pod_obstacles = [gid(n) for n in ("turret", "upper_arm", "forearm", "base")]
        self.tcp = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_SITE, "tcp")
        self._ft = np.zeros(6)

    def _dist(self, g1: int, g2: int) -> float:
        return float(mj.mj_geomDistance(self.m, self.d, g1, g2, 0.5, self._ft))

    def extra_clearances_mm(self, q: np.ndarray) -> dict[str, float]:
        self.d.qpos[:] = 0
        self.d.qpos[: len(q)] = q
        mj.mj_forward(self.m, self.d)
        arm_table = min(self._dist(g, self.g_table) for g in self.g_upper)
        arm_drawer = min(self._dist(g, self.g_drawer) for g in self.g_upper)
        return {
            "arm_above_turret_to_table": 1000 * min(arm_table, float(self.d.site_xpos[self.tcp][2])),
            "arm_to_drawer": 1000 * arm_drawer,
            "pod_to_table": 1000 * self._dist(self.g_pod, self.g_table),
            "pod_to_drawer": 1000 * self._dist(self.g_pod, self.g_drawer),
            "pod_to_arm": 1000 * min(self._dist(self.g_pod, g) for g in self.g_pod_obstacles),
        }

    def check_pose(self, q5: np.ndarray) -> tuple[bool, dict]:
        q = np.r_[q5, GRIPPER_OPEN]
        bad = self.gov.check_joints(q)
        if bad is not None:
            return False, {"refusal": bad.code}
        if self.arm.contacts(q):
            return False, {"refusal": "CONTACT"}
        info = {"roarm_table_clearance": self.arm.table_clearance_mm(q), **self.extra_clearances_mm(q)}
        ok = (
            info["roarm_table_clearance"] >= MIN_CLEARANCE_MM
            and info["arm_above_turret_to_table"] >= MIN_CLEARANCE_MM
            and info["arm_to_drawer"] >= MIN_CLEARANCE_MM
            and info["pod_to_table"] >= MIN_CLEARANCE_MM
            and info["pod_to_drawer"] >= MIN_CLEARANCE_MM
            and info["pod_to_arm"] >= 5.0
        )
        return ok, info

    def check_path(self, start5: np.ndarray, goal5: np.ndarray) -> tuple[bool, dict]:
        start = np.r_[start5, GRIPPER_OPEN]
        goal = np.r_[goal5, GRIPPER_OPEN]
        plan = self.gov.check_path(start, goal)
        if isinstance(plan, Refusal):
            return False, {"refusal": plan.code, "message": plan.message}
        floor = self.gov.envelope.planning_clearance_mm
        worst = math.inf
        for wp in interpolate(start, goal, self.gov.envelope.max_waypoint_step):
            c = self.extra_clearances_mm(wp)
            w = min(c["pod_to_table"], c["pod_to_drawer"], c["arm_to_drawer"])
            worst = min(worst, w)
            if w < floor or c["pod_to_arm"] < 5.0:
                return False, {"refusal": "POD_OR_DRAWER", "clearances": c}
        return True, {
            "waypoints": len(plan.waypoints),
            "roarm_min_clearance_mm": plan.min_clearance_mm,
            "pod_drawer_min_clearance_mm": worst,
        }


@dataclass
class Candidate:
    q: np.ndarray
    board: str
    n_corners: int
    depth_m: float
    R_cam: np.ndarray  # world <- camera rotation
    view_deg: float  # angle between optical axis and board normal
    info: dict


def _visible(truth: Truth, q: np.ndarray, board: str, margin_px: float = 15) -> tuple[int, float, float]:
    T_wc = fk_link5(q) @ truth.T_l5_cam
    T_cb = inv(T_wc) @ truth.boards[board]
    P = (T_cb[:3, :3] @ corners_3d(board).T).T + T_cb[:3, 3]
    if np.all(P[:, 2] <= 0.02):
        return 0, 0.0, 0.0
    front = P[:, 2] > 0.02
    px = (truth.K @ (P[front] / P[front, 2:3]).T).T[:, :2]
    ins = (
        (px[:, 0] > margin_px)
        & (px[:, 0] < truth.W - margin_px)
        & (px[:, 1] > margin_px)
        & (px[:, 1] < truth.H - margin_px)
    )
    n = int(ins.sum())
    depth = float(np.mean(P[front][ins, 2])) if n else 0.0
    normal_cam = -T_cb[:3, 2]  # board z points into the paper
    view = math.degrees(math.acos(np.clip(-normal_cam[2], -1, 1)))
    return n, depth, view


def sample_candidates(
    rng: np.random.Generator,
    n_samples: int,
    safety: SafetyModel,
    truth: Truth,
    boards: dict[str, tuple[int, float, float]],
    max_view_deg: float = 55.0,
) -> list[Candidate]:
    """boards: name -> (min corners in view, min depth m, max depth m)."""
    lo = safety.gov.lower[:5]
    hi = safety.gov.upper[:5]
    out = []
    for _ in range(n_samples):
        q = rng.uniform(lo, hi)
        q[0] = rng.uniform(-1.6, 1.6)
        best = None
        for b, (nmin, dmin, dmax) in boards.items():
            n, depth, view = _visible(truth, q, b)
            if n >= nmin and dmin <= depth <= dmax and view <= max_view_deg and (best is None or n > best[1]):
                best = (b, n, depth, view)
        if best is None:
            continue
        ok, info = safety.check_pose(q)
        if not ok:
            continue
        R = (fk_link5(q) @ truth.T_l5_cam)[:3, :3]
        out.append(Candidate(q, best[0], best[1], best[2], R, best[3], info))
    return out


def select_diverse(cands: list[Candidate], n: int, rng: np.random.Generator) -> list[Candidate]:
    """Greedy farthest-point selection on camera orientation (deg) + position of view; prefixes stay diverse."""
    if not cands:
        return []
    chosen = [int(np.argmax([c.n_corners for c in cands]))]

    def d(i: int, j: int) -> float:
        a, b = cands[i], cands[j]
        return (
            rot_angle_deg(a.R_cam.T @ b.R_cam)
            + 0.3 * abs(a.depth_m - b.depth_m) * 1000
            + (40 if a.board != b.board else 0)
        )

    mind = np.array([d(i, chosen[0]) for i in range(len(cands))])
    while len(chosen) < min(n, len(cands)):
        k = int(np.argmax(mind))
        chosen.append(k)
        mind = np.minimum(mind, [d(i, k) for i in range(len(cands))])
    return [cands[i] for i in chosen]


def build_plan(seed: int = 7, n_poses: int = 40, n_samples: int = 60000, drawer_top_m: float = DRAWER_TOP_M) -> dict:
    rng = np.random.default_rng(seed)
    safety = SafetyModel(drawer_top_m)
    truth = nominal_truth()
    home5 = np.array(HOME[:5])
    # Mostly board A (intrinsics + hand-eye); a few far views of the landmarks C1-C4.
    a_cands = sample_candidates(rng, n_samples, safety, truth, {"A": (40, 0.06, 0.26)})
    c_cands = sample_candidates(
        rng, n_samples // 2, safety, truth, {b: (16, 0.12, 0.45) for b in ("C1", "C2", "C3", "C4")}
    )
    n_c = max(4, n_poses // 6)
    picked = select_diverse(a_cands, 4 * n_poses, rng)
    picked_c = select_diverse(c_cands, 3 * n_c, rng)
    poses, prev = [], home5
    pools = [picked, picked_c]
    want = [n_poses - n_c, n_c]
    for pool, k in zip(pools, want):
        taken = 0
        for c in pool:
            if taken >= k:
                break
            ok_home, info_home = safety.check_path(home5, c.q)
            if not ok_home:
                continue
            ok_prev, info_prev = safety.check_path(prev, c.q)
            poses.append(
                {
                    "index": len(poses),
                    "joints_rad": [round(float(v), 5) for v in c.q],
                    "joints_deg": [round(math.degrees(float(v)), 2) for v in c.q],
                    "gripper": GRIPPER_OPEN,
                    "board": c.board,
                    "expected_corners_nominal": c.n_corners,
                    "camera_to_board_mm_nominal": round(c.depth_m * 1000, 1),
                    "view_angle_deg": round(c.view_deg, 1),
                    "clearances_mm": {k2: round(v, 1) for k2, v in c.info.items()},
                    "path_from_home": info_home,
                    "path_from_previous": "direct" if ok_prev else "via_home",
                }
            )
            prev = c.q if ok_prev else c.q
            taken += 1
    # Interleave so any prefix of the list contains some C views (prefix = smaller session).
    a = [p for p in poses if p["board"] == "A"]
    cc = [p for p in poses if p["board"] != "A"]
    order = []
    step = max(1, len(a) // max(1, len(cc)))
    for i, p in enumerate(a):
        order.append(p)
        if (i + 1) % step == 0 and cc:
            order.append(cc.pop(0))
    order += cc
    # Re-check paths in the final order, and flag poses whose safety depends on the (unknown) drawer height.
    heights = tuple(h for h in (0.10, 0.15, 0.20, 0.30, TALL_DRAWER_M) if h > drawer_top_m)
    tall = {h: SafetyModel(h) for h in heights}
    prev = home5
    for i, p in enumerate(order):
        p["index"] = i
        q = np.array(p["joints_rad"])
        ok_prev, _ = safety.check_path(prev, q)
        p["path_from_previous"] = "direct" if ok_prev else "via_home"
        safe_up_to = drawer_top_m
        for h in heights:  # largest tested drawer-top height at which pose and both paths stay safe
            m = tall[h]
            if not (m.check_pose(q)[0] and m.check_path(home5, q)[0] and m.check_path(prev, q)[0]):
                break
            safe_up_to = h
        p["max_safe_drawer_top_m"] = safe_up_to
        p["depends_on_drawer_height"] = safe_up_to < TALL_DRAWER_M
        prev = q
    return {
        "units": {"joints_rad": "rad", "joints_deg": "deg", "clearances_mm": "mm"},
        "joint_order": ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll"],
        "rest_pose_rad": [float(v) for v in HOME],
        "checks": __doc__.strip(),
        "assumptions": {
            "board_A_page_centre_m": NOMINAL_BOARDS["A"][:3],
            "board_A_long_side": "across (world y)",
            "C_board_page_centres_m": {k: v[:3] for k, v in NOMINAL_BOARDS.items() if k != "A"},
            "drawer_top_m": drawer_top_m,
            "drawer_footprint_centre_half_m": [DRAWER_XY[0].tolist(), DRAWER_XY[1].tolist()],
            "max_safe_drawer_top_m": "largest drawer-top height (of 0.06/0.10/0.15/0.20/0.30/0.40 m) at which the "
            "pose and its paths pass; skip poses below the measured height",
            "camera_mount_link5_m": nominal_mount()[:3, 3].tolist(),
            "camera_tilt_deg": 34,
            "camera_hfov_deg": 60,
            "pod_radius_m_incl_uncertainty": POD_RADIUS_M,
        },
        "how_to_run": "Move in list order. 'via_home' = go to rest first. Hold still 1 s, read joints, take photo.",
        "poses": order,
    }


def eval_poses(seed: int = 99, n: int = 15) -> list[np.ndarray]:
    """Held-out 'working' poses: camera looks at the grasp area from 120-250 mm (mean depth), at most 35 deg off
    vertical, like before a grasp. Not part of the capture plan."""
    rng = np.random.default_rng(seed)
    safety = SafetyModel()
    truth = nominal_truth()
    grasp = _table_board(0.225, 0.0, 0.0, (0.0, -1.0), "B")  # only used as a 252x180 mm region marker
    truth.boards = {"B": grasp}
    c = sample_candidates(rng, 60000, safety, truth, {"B": (20, 0.12, 0.25)}, max_view_deg=35)
    return [x.q for x in select_diverse(c, n, rng)]


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out/capture_plan.json")
    ap.add_argument("--n", type=int, default=40)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--drawer-top-m", type=float, default=DRAWER_TOP_M, help="measured drawer-top height (C4)")
    args = ap.parse_args()
    plan = build_plan(args.seed, args.n, drawer_top_m=args.drawer_top_m)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(plan, indent=1))
    n = len(plan["poses"])
    boards = {}
    for p in plan["poses"]:
        boards[p["board"]] = boards.get(p["board"], 0) + 1
    print(f"wrote {args.out}: {n} poses {boards}")


if __name__ == "__main__":
    main()
