"""Synthetic ground truth and MuJoCo rendering of the wrist camera.

The arm is roarm_mcp's MJCF. We add: textured board quads (no collision), and a camera on link5 at the true mount.
MuJoCo renders an ideal pinhole image. Lens distortion and a free principal point are applied afterwards by an exact
inverse warp (MuJoCo's renderer has no lens distortion), then blur and sensor noise.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import cache

import cv2
import mujoco as mj
import numpy as np
from roarm_mcp.model import build_mjcf

from .boards import A4_LONG_M, A4_SHORT_M, BOARDS, page_image
from .geometry import CHAIN_BODIES, CV_TO_MJ_CAM, Kinematics, euler_xyz, fk_link5, inv, quat_wxyz, rt, undistort_exact

# Nominal (assumed) camera-pod mount. link5 frame: z = tool axis (forward), at roll 0 with the tool horizontal
# +y points down (towards the jaw) and +x points to the arm's right. "Above" the wrist is therefore -y.
NOMINAL_CAM_POS = np.array(
    [0.012, -0.030, 0.060]
)  # x: side, y: up (-), z: forward. z and the side sign are NOT given: open
NOMINAL_TILT_DEG = 34.0

TEX_PX_PER_MM = {"A": 16.0, "B": 8.0, "C1": 8.0, "C2": 8.0, "C3": 8.0, "C4": 8.0}
DRAWER_TOP_M = 0.060  # height of the drawer top under C4: unknown, assumed
HIDDEN_BODIES = ("link5", "jaw")


def nominal_mount(tilt_deg: float = NOMINAL_TILT_DEG, upside_down: bool = False) -> np.ndarray:
    """T_link5_cam (OpenCV camera axes) for the nominal mount."""
    a = math.radians(tilt_deg)
    z = np.array([0, math.sin(a), math.cos(a)])  # forward, tilted towards link5 +y (down)
    y = np.array([0, math.cos(a), -math.sin(a)])
    x = np.cross(y, z)
    R = np.column_stack([x, y, z])
    if upside_down:
        R = R @ np.diag([-1.0, -1.0, 1.0])
    return rt(R, NOMINAL_CAM_POS)


def _table_board(cx: float, cy: float, z: float, x_axis: tuple[float, float], name: str) -> np.ndarray:
    """T_world_board for a board lying face up, its page centred at (cx, cy), board x along x_axis (world xy)."""
    xa = np.array([x_axis[0], x_axis[1], 0.0])
    za = np.array([0, 0, -1.0])
    ya = np.cross(za, xa)
    R = np.column_stack([xa, ya, za])
    s = BOARDS[name]
    w, h = s.size_m
    centre_in_board = np.array([w / 2, h / 2, 0.0])  # the board is centred on the page
    return rt(R, np.array([cx, cy, z]) - R @ centre_in_board)


# Board spots from the table layout sketch (arm forward = +x, left = +y).
NOMINAL_BOARDS: dict[str, tuple[float, float, float, tuple[float, float]]] = {
    "A": (0.225, 0.0, 0.0, (0.0, -1.0)),  # temporarily in the grasp area, long side across
    "C1": (0.250, 0.300, 0.0, (1.0, 0.0)),
    "C2": (0.520, 0.0, 0.0, (0.0, -1.0)),
    "C3": (0.250, -0.300, 0.0, (-1.0, 0.0)),
    "C4": (0.060, -0.325, DRAWER_TOP_M, (0.0, -1.0)),
}
PAPER_Z = 0.0003  # boards sit this far above their support to avoid z-fighting; part of the truth


@dataclass
class Truth:
    W: int
    H: int
    K: np.ndarray
    dist: np.ndarray  # k1 k2 p1 p2 k3
    T_l5_cam: np.ndarray
    boards: dict[str, np.ndarray]  # T_world_board
    upside_down: bool = False
    meta: dict = field(default_factory=dict)
    kin: Kinematics | None = None  # None = the arm is exactly roarm_mcp's nominal model


def random_kinematics(
    rng: np.random.Generator,
    offset_deg: float = 2.0,
    link_mm: float = 1.0,
    offset_joints: tuple[int, ...] = (0, 1, 2, 3, 4),
) -> Kinematics:
    """Systematic arm errors: joint zero offsets uniform in +-offset_deg on the given joints, and every link position
    (base height, shoulder->elbow, elbow->wrist, wrist->roll; per axis) uniform in +-link_mm."""
    off = np.zeros(5)
    for j in offset_joints:
        off[j] = math.radians(rng.uniform(-offset_deg, offset_deg))
    d = np.zeros((len(CHAIN_BODIES), 3))
    d[0, 2] = rng.uniform(-1, 1) * link_mm / 1000  # base height only: x/y of the base is the world origin by definition
    d[2:] = rng.uniform(-1, 1, (len(CHAIN_BODIES) - 2, 3)) * link_mm / 1000  # link1 sits on the base axis (0 0 0)
    return Kinematics(off, d)


def random_truth(
    rng: np.random.Generator,
    W: int = 1280,
    H: int = 720,
    boards: tuple[str, ...] = ("A", "C1", "C2", "C3", "C4"),
    upside_down: bool | None = None,
    pos_jitter_m: float = 0.010,
    rot_jitter_deg: float = 8.0,
) -> Truth:
    hfov = math.radians(rng.uniform(56, 64))
    fx = (W / 2) / math.tan(hfov / 2)
    fy = fx * rng.uniform(0.995, 1.005)
    cx = (W - 1) / 2 + rng.uniform(-20, 20)
    cy = (H - 1) / 2 + rng.uniform(-20, 20)
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    while True:  # a plausible lens: the radial mapping must stay monotonic well past the image corner
        dist = np.array(
            [
                rng.uniform(-0.35, 0.05),
                rng.uniform(-0.05, 0.20),
                rng.uniform(-2e-3, 2e-3),
                rng.uniform(-2e-3, 2e-3),
                0.0,
            ]
        )
        r_corner = math.hypot(W / 2 / fx, H / 2 / fy)
        r = np.linspace(0, 1.5 * r_corner, 200)
        rd = r * (1 + dist[0] * r**2 + dist[1] * r**4)
        if np.all(np.diff(rd) > 0.3 * (r[1] - r[0])):
            break
    if upside_down is None:
        upside_down = bool(rng.random() < 0.5)
    T = nominal_mount(upside_down=upside_down)
    dR = euler_xyz(*np.radians(rng.uniform(-rot_jitter_deg, rot_jitter_deg, 3)))
    T = rt(T[:3, :3] @ dR, T[:3, 3] + rng.uniform(-pos_jitter_m, pos_jitter_m, 3))
    bp = {}
    for name in boards:
        cx_, cy_, z, xa = NOMINAL_BOARDS[name]
        yaw = math.radians(rng.uniform(-8, 8))
        c, s = math.cos(yaw), math.sin(yaw)
        xa2 = (c * xa[0] - s * xa[1], s * xa[0] + c * xa[1])
        bp[name] = _table_board(cx_ + rng.uniform(-0.02, 0.02), cy_ + rng.uniform(-0.02, 0.02), z + PAPER_Z, xa2, name)
    return Truth(W, H, K, dist, T, bp, upside_down)


# ---------------------------------------------------------------------------------------------- MuJoCo scene
@cache
def _texture_png(name: str) -> tuple[bytes, float, float]:
    page, x0, y0 = page_image(name, TEX_PX_PER_MM[name])
    ok, buf = cv2.imencode(".png", page)
    assert ok
    return buf.tobytes(), x0, y0


def scene_xml(truth: Truth, render_fovy_deg: float, off_w: int, off_h: int) -> tuple[str, dict[str, bytes]]:
    xml = build_mjcf()
    assets: dict[str, bytes] = {}
    tex, mats, geoms = [], [], []
    for name, T in truth.boards.items():
        png, x0, y0 = _texture_png(name)
        assets[f"board_{name}.png"] = png
        # Page quad in the board frame (z = 0). Texture u along +x, v along +y of the page image.
        xs = (-x0, A4_LONG_M - x0)
        ys = (-y0, A4_SHORT_M - y0)
        verts = [(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1])]
        uv = [(0, 0), (1, 0), (1, 1), (0, 1)]
        v_str = " ".join(f"{x:.6f} {y:.6f} 0" for x, y in verts)
        uv_str = " ".join(f"{u} {v}" for u, v in uv)
        # Board z points into the paper; the visible face is towards -z, so wind the triangles for normal -z.
        tex.append(f'<texture name="t_{name}" type="2d" file="board_{name}.png"/>')
        mats.append(f'<material name="m_{name}" texture="t_{name}" specular="0.05" shininess="0.1" reflectance="0"/>')
        mats.append(f'<mesh name="q_{name}" vertex="{v_str}" texcoord="{uv_str}" face="0 2 1 0 3 2" inertia="shell"/>')
        q = quat_wxyz(T[:3, :3])
        geoms.append(
            f'<geom name="board_{name}" type="mesh" mesh="q_{name}" material="m_{name}" contype="0" conaffinity="0" '
            f'group="0" pos="{T[0, 3]:.6f} {T[1, 3]:.6f} {T[2, 3]:.6f}" '
            f'quat="{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}"/>'
        )
    Rmj = truth.T_l5_cam[:3, :3] @ CV_TO_MJ_CAM
    qc = quat_wxyz(Rmj)
    p = truth.T_l5_cam[:3, 3]
    cam = (
        f'<camera name="wrist" pos="{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}" '
        f'quat="{qc[0]:.9f} {qc[1]:.9f} {qc[2]:.9f} {qc[3]:.9f}" fovy="{render_fovy_deg:.9f}"/>'
    )
    xml = xml.replace('offwidth="640" offheight="480"', f'offwidth="{off_w}" offheight="{off_h}"')
    xml = xml.replace('<map znear="0.01"', '<map znear="0.002"')
    xml = xml.replace("</asset>", "\n".join(tex + mats) + "\n  </asset>", 1)
    xml = xml.replace('<geom name="table"', "\n".join(geoms) + '\n    <geom name="table"', 1)
    xml = xml.replace('<site name="tcp"', cam + '\n                <site name="tcp"', 1)
    xml = xml.replace("<compiler ", '<compiler texturedir="." ', 1)
    return xml, assets


class WristCamRenderer:
    """Renders what the wrist camera sees, with the truth's intrinsics and distortion."""

    def __init__(self, truth: Truth, supersample: float = 2.0, max_canvas: int = 4096) -> None:
        self.truth = truth
        W, H = truth.W, truth.H
        # Undistorted normalised coordinates of every output pixel.
        uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
        pts = np.stack([uu.ravel(), vv.ravel()], 1)
        und = undistort_exact(pts, truth.K, truth.dist).reshape(H, W, 2)
        back, _ = cv2.projectPoints(
            np.c_[und.reshape(-1, 2), np.ones(W * H)], np.zeros(3), np.zeros(3), truth.K, truth.dist
        )
        if np.max(np.abs(back.reshape(-1, 2) - pts)) > 1e-3:
            raise ValueError("lens model cannot be inverted over the image; distortion is implausible")
        f = supersample * max(truth.K[0, 0], truth.K[1, 1])
        half_w = f * float(np.max(np.abs(und[..., 0]))) + 4
        half_h = f * float(np.max(np.abs(und[..., 1]))) + 4
        scale = min(1.0, (max_canvas / 2) / max(half_w, half_h))
        f *= scale
        self.Wr = 2 * math.ceil(half_w * scale)
        self.Hr = 2 * math.ceil(half_h * scale)
        self.f_render = f
        fovy = math.degrees(2 * math.atan((self.Hr / 2) / f))
        # A centred OpenGL projection puts the principal point at (Wr/2 - 0.5, Hr/2 - 0.5) in OpenCV pixel coords.
        cxr, cyr = self.Wr / 2 - 0.5, self.Hr / 2 - 0.5
        self.map_x = (f * und[..., 0] + cxr).astype(np.float32)
        self.map_y = (f * und[..., 1] + cyr).astype(np.float32)
        xml, assets = scene_xml(truth, fovy, self.Wr, self.Hr)
        self.model = mj.MjModel.from_xml_string(xml, assets)
        self.data = mj.MjData(self.model)
        self.renderer = mj.Renderer(self.model, self.Hr, self.Wr)
        self.cam_id = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_CAMERA, "wrist")
        # The primitive hand/jaw boxes of link5 are not the real gripper, and where the pod sits relative to them is
        # unknown, so they would fill the image unrealistically. Hide them from the wrist camera (group 5, disabled);
        # the rest of the arm still occludes. The pipeline's outlier rejection handles partial occlusion.
        hide = {mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_BODY, n) for n in HIDDEN_BODIES}
        for g in range(self.model.ngeom):
            if int(self.model.geom_bodyid[g]) in hide:
                self.model.geom_group[g] = 5
        self.scene_option = mj.MjvOption()
        self.scene_option.geomgroup[5] = 0
        # Systematic arm errors in the truth: shift the link bodies; joint offsets are applied in render_ideal.
        if truth.kin is not None:
            for i, n in enumerate(CHAIN_BODIES):
                self.model.body_pos[mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_BODY, n)] += truth.kin.link_dpos[i]

    def close(self) -> None:
        self.renderer.close()

    def camera_pose(self, q: np.ndarray) -> np.ndarray:
        """True T_world_cam (OpenCV axes) from noise-free joint readings."""
        return fk_link5(q, self.truth.kin) @ self.truth.T_l5_cam

    def render_ideal(self, q: np.ndarray) -> np.ndarray:
        self.data.qpos[:] = 0
        self.data.qpos[: len(q)] = q
        if self.truth.kin is not None:
            self.data.qpos[:5] += self.truth.kin.joint_offset  # q is a reading; the arm is at reading + offset
        mj.mj_forward(self.model, self.data)
        self.renderer.update_scene(self.data, camera=self.cam_id, scene_option=self.scene_option)
        return self.renderer.render()

    def render(
        self, q: np.ndarray, rng: np.random.Generator | None = None, blur_sigma: float = 0.7, noise_std: float = 2.0
    ) -> np.ndarray:
        """Grey uint8 image as the real camera would deliver it (distorted, slightly blurred, noisy)."""
        ideal = cv2.cvtColor(self.render_ideal(q), cv2.COLOR_RGB2GRAY).astype(np.float32)
        img = cv2.remap(ideal, self.map_x, self.map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        if blur_sigma > 0:
            img = cv2.GaussianBlur(img, (0, 0), blur_sigma)
        if rng is not None and noise_std > 0:
            img = img + rng.normal(0, noise_std, img.shape).astype(np.float32)
        return np.clip(img + 0.5, 0, 255).astype(np.uint8)


def project_board_corners(
    truth: Truth, q: np.ndarray, board: str, corners_board: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """True pixel positions of board points, and their depth (z in camera). q: noise-free joint readings."""
    T_cam_board = inv(fk_link5(q, truth.kin) @ truth.T_l5_cam) @ truth.boards[board]
    P = (T_cam_board[:3, :3] @ corners_board.T).T + T_cam_board[:3, 3]
    px, _ = cv2.projectPoints(P.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), truth.K, truth.dist)
    return px.reshape(-1, 2), P[:, 2]
