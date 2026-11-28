"""Rigid transforms and forward kinematics to the wrist-roll link (link5)."""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import cache

import cv2
import mujoco as mj
import numpy as np
from roarm_mcp.model import build_mjcf

ARM_DOF = 5
CHAIN_BODIES = ("base_link", "link1", "link2", "link3", "link4", "link5")


def rt(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.ravel(t)
    return T


def inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return rt(R.T, -R.T @ t)


def rodrigues(v: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(v, np.float64).reshape(3, 1))[0]


def rvec(R: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(R, np.float64))[0].ravel()


def T_from_vec(x: np.ndarray) -> np.ndarray:
    """6-vector (rotation vector, translation) -> 4x4."""
    return rt(rodrigues(x[:3]), x[3:6])


def vec_from_T(T: np.ndarray) -> np.ndarray:
    return np.concatenate([rvec(T[:3, :3]), T[:3, 3]])


def rot_angle_deg(R: np.ndarray) -> float:
    c = (np.trace(R) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def quat_wxyz(R: np.ndarray) -> np.ndarray:
    q = np.zeros(4)
    mj.mju_mat2Quat(q, np.asarray(R, np.float64).ravel())
    return q


def euler_xyz(rx: float, ry: float, rz: float) -> np.ndarray:
    """Intrinsic rotations, radians."""

    def Rx(a: float) -> np.ndarray:
        c, s = np.cos(a), np.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    def Ry(a: float) -> np.ndarray:
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def Rz(a: float) -> np.ndarray:
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    return Rx(rx) @ Ry(ry) @ Rz(rz)


@cache
def _chain() -> list[tuple[np.ndarray, np.ndarray]]:
    """Fixed (pos, rotation) of base_link, link1..link5 relative to their parent, from roarm_mcp's MJCF."""
    m = mj.MjModel.from_xml_string(build_mjcf())
    out = []
    for name in CHAIN_BODIES:
        b = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, name)
        R = np.zeros(9)
        mj.mju_quat2Mat(R, m.body_quat[b])
        out.append((m.body_pos[b].copy(), R.reshape(3, 3)))
    # Every arm joint in that model is a hinge about the body's local z axis, at the body origin.
    for j in range(ARM_DOF):
        assert np.allclose(m.jnt_axis[j], [0, 0, 1]) and np.allclose(m.jnt_pos[j], 0)
    return out


@dataclass
class Kinematics:
    """Deviation of a (real or simulated) arm from roarm_mcp's nominal model.

    Sign convention, used everywhere: true joint angle = joint reading + joint_offset (rad). link_dpos (6, 3) is
    added to the nominal body position of base_link, link1..link5 in its parent frame (m), i.e. link-length errors.
    """

    joint_offset: np.ndarray = field(default_factory=lambda: np.zeros(ARM_DOF))
    link_dpos: np.ndarray = field(default_factory=lambda: np.zeros((len(CHAIN_BODIES), 3)))

    def is_nominal(self) -> bool:
        return not (np.any(self.joint_offset) or np.any(self.link_dpos))


def fk_link5(q: np.ndarray, kin: Kinematics | None = None) -> np.ndarray:
    """World (table) frame -> link5 frame, 4x4, metres. q: at least 5 joint READINGS in radians.

    kin: None = roarm_mcp's nominal model. Otherwise the joint angle is q + kin.joint_offset and the link positions
    are shifted by kin.link_dpos.
    """
    if kin is not None:
        q = np.asarray(q[:ARM_DOF], np.float64) + kin.joint_offset
    T = np.eye(4)
    for i, (p, R) in enumerate(_chain()):
        T = T @ rt(R, p if kin is None else p + kin.link_dpos[i])
        if i >= 1:
            a = float(q[i - 1])
            c, s = np.cos(a), np.sin(a)
            T = T @ rt(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.zeros(3))
    return T


# OpenCV camera (x right, y down, z forward) -> MuJoCo camera (x right, y up, looks along -z).
CV_TO_MJ_CAM = np.diag([1.0, -1.0, -1.0])


def distort_normalized(xy: np.ndarray, dist: np.ndarray) -> np.ndarray:
    """OpenCV 5-coefficient model (k1 k2 p1 p2 k3) on normalised coordinates, (N, 2)."""
    k1, k2, p1, p2, k3 = (list(np.ravel(dist)) + [0.0] * 5)[:5]
    x, y = xy[:, 0], xy[:, 1]
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2**3
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.stack([xd, yd], 1)


def undistort_exact(px: np.ndarray, K: np.ndarray, dist: np.ndarray, iters: int = 20) -> np.ndarray:
    """Pixels -> undistorted normalised coordinates, solved by Newton iteration to ~1e-12."""
    px = np.asarray(px, np.float64).reshape(-1, 2)
    xd = np.stack([(px[:, 0] - K[0, 2]) / K[0, 0], (px[:, 1] - K[1, 2]) / K[1, 1]], 1)
    x = cv2.undistortPoints(px.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    h = 1e-7
    for _ in range(iters):
        f = distort_normalized(x, dist) - xd
        if np.max(np.abs(f)) < 1e-13:
            break
        jx = (distort_normalized(x + [h, 0], dist) - distort_normalized(x, dist)) / h
        jy = (distort_normalized(x + [0, h], dist) - distort_normalized(x, dist)) / h
        a, b, c, d = jx[:, 0], jy[:, 0], jx[:, 1], jy[:, 1]
        det = a * d - b * c
        x = x - np.stack([(d * f[:, 0] - b * f[:, 1]) / det, (-c * f[:, 0] + a * f[:, 1]) / det], 1)
    return x
