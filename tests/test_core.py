"""Core math: noise-free round trips must recover the truth within tight tolerances."""

from __future__ import annotations

import math

import cv2
import mujoco as mj
import numpy as np
import pytest
from roarm_mcp.model import GRIPPER_OPEN
from roarm_mcp.sim import ArmModel

from arm_calib.boards import BOARDS, corners_3d, cv_board, page_image
from arm_calib.calibrate import (
    HAND_EYE_METHODS,
    Calibration,
    Frame,
    backproject_to_plane,
    calibrate,
    calibrate_intrinsics,
    image_upside_down,
)
from arm_calib.detect import BoardDetection, detect
from arm_calib.geometry import distort_normalized, fk_link5, rot_angle_deg, undistort_exact
from arm_calib.plan import SafetyModel, nominal_truth, sample_candidates, select_diverse
from arm_calib.scene import WristCamRenderer, project_board_corners, random_truth


def _can_render() -> bool:
    """MuJoCo rendering needs an OpenGL context; GitHub's macOS runners have none."""
    try:
        model = mj.MjModel.from_xml_string("<mujoco><worldbody><geom size='.1'/></worldbody></mujoco>")
        renderer = mj.Renderer(model, 8, 8)
        renderer.close()
        return True
    except Exception:
        return False


needs_gl = pytest.mark.skipif(not _can_render(), reason="no OpenGL context for MuJoCo rendering on this machine")


@pytest.fixture(scope="module")
def poses() -> list[np.ndarray]:
    rng = np.random.default_rng(5)
    s = SafetyModel()
    c = sample_candidates(rng, 15000, s, nominal_truth(), {"A": (60, 0.06, 0.26)})
    return [x.q for x in select_diverse(c, 20, rng)]


def synthetic_frames(truth, qs, boards=("A",)) -> list[Frame]:
    frames = []
    for q in qs:
        dets = []
        for b in boards:
            P = corners_3d(b)
            px, z = project_board_corners(truth, q, b, P)
            ok = (z > 0.02) & (px[:, 0] > 0) & (px[:, 0] < truth.W - 1) & (px[:, 1] > 0) & (px[:, 1] < truth.H - 1)
            # Drop points far outside the field of view that the polynomial lens folds back into the image.
            T = np.linalg.inv(fk_link5(q, truth.kin) @ truth.T_l5_cam) @ truth.boards[b]
            Pc = (T[:3, :3] @ P.T).T + T[:3, 3]
            with np.errstate(all="ignore"):
                ok &= np.linalg.norm(undistort_exact(px, truth.K, truth.dist) - Pc[:, :2] / Pc[:, 2:3], axis=1) < 1e-6
            if ok.sum() >= 8:
                dets.append(BoardDetection(b, np.flatnonzero(ok), px[ok]))
        frames.append(Frame(np.asarray(q, float), dets))
    return frames


def test_fk_matches_mujoco():
    arm = ArmModel()
    b = mj.mj_name2id(arm.model, mj.mjtObj.mjOBJ_BODY, "link5")
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = rng.uniform(arm.lower[:5], arm.upper[:5])
        arm._set(np.r_[q, GRIPPER_OPEN])
        T = fk_link5(q)
        assert np.allclose(T[:3, 3], arm.data.xpos[b], atol=1e-12)
        assert np.allclose(T[:3, :3], arm.data.xmat[b].reshape(3, 3), atol=1e-12)


def test_undistort_inverts_distort():
    K = np.array([[1100, 0, 640], [0, 1102, 360], [0, 0, 1.0]])
    dist = np.array([-0.3, 0.1, 1e-3, -1e-3, 0.0])
    rng = np.random.default_rng(1)
    px = rng.uniform([0, 0], [1280, 720], (500, 2))
    xy = undistort_exact(px, K, dist)
    back = distort_normalized(xy, dist) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
    assert np.max(np.abs(back - px)) < 1e-8


def test_board_definitions_match_print_conventions():
    for name, s in BOARDS.items():
        b = cv_board(name)
        assert not b.getLegacyPattern()
        assert int(b.getIds().min()) == s.first_id and int(b.getIds().max()) == s.first_id + s.n_markers - 1
        page, _, _ = page_image(name, 8.0 if name != "A" else 16.0)
        d = detect(page, (name,))
        assert len(d) == 1 and len(d[0].ids) == (s.cols - 1) * (s.rows - 1)


@needs_gl
def test_render_matches_projection(poses):
    """The MuJoCo render (camera convention, texture placement, principal point, distortion warp) agrees with the
    OpenCV projection of the truth to a small fraction of a pixel."""
    truth = random_truth(np.random.default_rng(3), upside_down=True)
    r = WristCamRenderer(truth)
    errs = []
    for q in poses[:4]:
        img = r.render(q, None, blur_sigma=0.7, noise_std=0.0)
        for d in detect(img):
            px, _ = project_board_corners(truth, q, d.board, corners_3d(d.board)[d.ids])
            errs.append(np.linalg.norm(d.corners - px, axis=1))
    r.close()
    e = np.concatenate(errs)
    assert e.size > 100
    assert np.median(e) < 0.1 and np.percentile(e, 90) < 0.3


@pytest.mark.parametrize("upside_down", [False, True])
def test_noise_free_round_trip(poses, upside_down):
    truth = random_truth(np.random.default_rng(11), upside_down=upside_down)
    frames = synthetic_frames(truth, poses, ("A",))
    res = calibrate(frames, (truth.W, truth.H), joint_sigma_deg=0.4, pixel_sigma=0.5)
    for name in ("ba", *HAND_EYE_METHODS):
        if name == "andreff":
            continue  # Andreff is the weakest linear method; checked separately with a looser bound
        cal = res[name]
        assert abs(cal.K[0, 0] - truth.K[0, 0]) < 0.05, name
        assert abs(cal.K[1, 2] - truth.K[1, 2]) < 0.05, name
        assert np.linalg.norm(cal.T_l5_cam[:3, 3] - truth.T_l5_cam[:3, 3]) < 2e-5, name  # 0.02 mm
        assert rot_angle_deg(cal.T_l5_cam[:3, :3].T @ truth.T_l5_cam[:3, :3]) < 0.005, name
        assert np.linalg.norm(cal.boards["A"][:3, 3] - truth.boards["A"][:3, 3]) < 5e-5, name
        assert image_upside_down(cal.T_l5_cam) == upside_down
    a = res["andreff"]
    assert np.linalg.norm(a.T_l5_cam[:3, 3] - truth.T_l5_cam[:3, 3]) < 1e-3


def test_backproject_round_trip(poses):
    truth = random_truth(np.random.default_rng(2))
    cal = Calibration(truth.K, truth.dist, truth.T_l5_cam, truth.boards, "truth")
    q = poses[0]
    for h in (0.0, 0.03):
        P = np.c_[
            np.random.default_rng(4).uniform(0.15, 0.3, 50),
            np.random.default_rng(5).uniform(-0.1, 0.1, 50),
            np.full(50, h),
        ]
        T_cw = np.linalg.inv(fk_link5(q) @ truth.T_l5_cam)
        Pc = (T_cw[:3, :3] @ P.T).T + T_cw[:3, 3]
        px, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), truth.K, truth.dist)
        px = px.reshape(-1, 2)
        ins = (Pc[:, 2] > 0) & (px[:, 0] >= 0) & (px[:, 0] < truth.W) & (px[:, 1] >= 0) & (px[:, 1] < truth.H)
        assert ins.sum() > 10  # the lens model is only invertible over the image, not beyond it
        back = backproject_to_plane(px[ins], q, cal, h)
        assert np.max(np.linalg.norm(back - P[ins], axis=1)) < 1e-8


def test_intrinsics_from_noise_free_views(poses):
    truth = random_truth(np.random.default_rng(21))
    K, dist, views, rms = calibrate_intrinsics(synthetic_frames(truth, poses), (truth.W, truth.H))
    assert rms < 1e-3
    assert np.allclose(K, truth.K, atol=0.02)
    assert np.allclose(dist[:4], truth.dist[:4], atol=1e-4)


def test_plan_poses_pass_roarm_checks(poses):
    s = SafetyModel()
    for q in poses:
        ok, info = s.check_pose(q)
        assert ok, info
        assert not s.arm.contacts(np.r_[q, GRIPPER_OPEN])
        assert s.arm.table_clearance_mm(np.r_[q, GRIPPER_OPEN]) >= 60.0
        assert info["arm_above_turret_to_table"] >= 60 and info["pod_to_table"] >= 60


# ------------------------------------------------------------------ systematic arm errors, re-localisation
def _kin(offset_deg=(0.0, 2.0, -1.5, 1.0, 0.0), link_mm=0.0, seed=8):
    from arm_calib.geometry import Kinematics

    d = np.random.default_rng(seed).uniform(-1, 1, (6, 3)) * link_mm / 1000
    d[1] = 0
    return Kinematics(np.radians(offset_deg), d)


def test_fk_matches_mujoco_with_systematic_errors():
    from arm_calib.geometry import CHAIN_BODIES

    kin = _kin((1.0, -2.0, 1.5, 0.7, -1.2), link_mm=2.0)
    arm = ArmModel()
    for i, n in enumerate(CHAIN_BODIES):
        arm.model.body_pos[mj.mj_name2id(arm.model, mj.mjtObj.mjOBJ_BODY, n)] += kin.link_dpos[i]
    b = mj.mj_name2id(arm.model, mj.mjtObj.mjOBJ_BODY, "link5")
    rng = np.random.default_rng(0)
    for _ in range(10):
        q = rng.uniform(arm.lower[:5], arm.upper[:5])
        arm.data.qpos[:] = 0
        arm.data.qpos[:5] = q + kin.joint_offset
        mj.mj_forward(arm.model, arm.data)
        T = fk_link5(q, kin)
        assert np.allclose(T[:3, 3], arm.data.xpos[b], atol=1e-12)
        assert np.allclose(T[:3, :3], arm.data.xmat[b].reshape(3, 3), atol=1e-12)


@needs_gl
def test_render_matches_projection_with_systematic_errors(poses):
    truth = random_truth(np.random.default_rng(4))
    truth.kin = _kin((1.0, -2.0, 1.5, 0.7, -1.2), link_mm=2.0)
    r = WristCamRenderer(truth)
    errs = []
    for q in poses[:2]:
        for d in detect(r.render(q, None, noise_std=0.0)):
            px, _ = project_board_corners(truth, q, d.board, corners_3d(d.board)[d.ids])
            errs.append(np.linalg.norm(d.corners - px, axis=1))
    r.close()
    e = np.concatenate(errs)
    assert e.size > 50 and np.median(e) < 0.1 and np.percentile(e, 90) < 0.3


def test_relocalisation_noise_free(poses):
    from arm_calib.relocalize import camera_from_boards, refine_joints, tcp_position, tool_pose

    truth = random_truth(np.random.default_rng(12))
    cal = Calibration(truth.K, truth.dist, truth.T_l5_cam, truth.boards, "truth")
    for q, f in zip(poses[:5], synthetic_frames(truth, poses[:5], ("A",))):
        T_true = fk_link5(q) @ truth.T_l5_cam
        q_bad = q + np.radians([0.5, -0.5, 0.5, -0.5, 0.5])
        T_wc, info = camera_from_boards(f.detections, cal, fk_link5(q_bad) @ truth.T_l5_cam)
        assert info["status"] == "ok"
        assert np.allclose(T_wc, T_true, atol=1e-8)
        assert np.allclose(tcp_position(tool_pose(T_wc, cal)), tcp_position(fk_link5(q)), atol=1e-8)
        T_wc2, _ = camera_from_boards(f.detections, cal, None)  # unseeded: must not return the mirror pose
        assert np.allclose(T_wc2, T_true, atol=1e-8)
        qh, _ = refine_joints(q_bad, f.detections, cal, math.radians(30))  # weak prior: data decide
        assert np.max(np.abs(qh - q)) < math.radians(1e-4)


def test_joint_offset_estimation_noise_free(poses):
    from arm_calib.calibrate import OBSERVABLE_OFFSET_JOINTS

    truth = random_truth(np.random.default_rng(13))
    truth.kin = _kin((0.0, 2.0, -1.5, 1.0, 0.0))
    frames = synthetic_frames(truth, poses, ("A",))
    res = calibrate(frames, (truth.W, truth.H), joint_sigma_deg=0.4, estimate_offsets=OBSERVABLE_OFFSET_JOINTS)
    cal = res["ba"]
    assert np.max(np.abs(np.degrees(cal.joint_offset - truth.kin.joint_offset))) < 1e-3
    assert np.linalg.norm(cal.T_l5_cam[:3, 3] - truth.T_l5_cam[:3, 3]) < 2e-5
    # Without the estimation the same data leave millimetres of error at the held-out query poses.
    std = calibrate(frames, (truth.W, truth.H), joint_sigma_deg=0.4)["ba"]
    assert np.linalg.norm(std.T_l5_cam[:3, 3] - truth.T_l5_cam[:3, 3]) > 1e-3


def test_base_and_roll_offsets_are_gauge(poses):
    """Base and wrist-roll offsets are absorbed by the board poses and the hand-eye: the tool still lands on the
    target, although world-frame numbers are off."""
    from arm_calib.evaluate_grasp import landing_bias, landing_error_mm

    truth = random_truth(np.random.default_rng(14))
    truth.kin = _kin((2.0, 0.0, 0.0, 0.0, -2.0))
    cal = calibrate(synthetic_frames(truth, poses, ("A",)), (truth.W, truth.H), joint_sigma_deg=0.4)["ba"]
    q = poses[0]
    P = np.c_[np.random.default_rng(1).uniform(0.17, 0.28, (20, 2)) * [1, 0], np.zeros(20)]
    P[:, 1] = np.random.default_rng(2).uniform(-0.08, 0.08, 20)
    T_cw = np.linalg.inv(fk_link5(q, truth.kin) @ truth.T_l5_cam)
    Pc = (T_cw[:3, :3] @ P.T).T + T_cw[:3, 3]
    px, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), truth.K, truth.dist)
    px = px.reshape(-1, 2)
    ins = (Pc[:, 2] > 0) & (px[:, 0] >= 0) & (px[:, 0] < truth.W) & (px[:, 1] >= 0) & (px[:, 1] < truth.H)
    assert ins.sum() >= 5
    est = backproject_to_plane(px[ins], q, cal, 0.0)
    world_err = 1000 * np.linalg.norm(est - P[ins], axis=1)
    assert world_err.max() > 3.0  # the base offset turns the estimated world
    assert landing_error_mm(est, P[ins], landing_bias(truth.kin, cal)).max() < 0.01


# ------------------------------------------------------------------ link lengths, closed loop
def test_equivalent_kinematics_reproduces_any_link_error():
    """The 3 offsets + IDENTIFIABLE_LINK_PARAMS reproduce every camera pose of an arm with arbitrary offsets and
    link errors, up to the gauge (world transform, hand-eye): the other 10 directions are invisible."""
    from arm_calib.evaluate_grasp import equivalent_kinematics
    from arm_calib.scene import random_kinematics

    truth = random_truth(np.random.default_rng(3))
    kin = random_kinematics(np.random.default_rng(4), offset_deg=2.0, link_mm=2.0)
    _, _, resid = equivalent_kinematics(kin, truth.T_l5_cam, n_q=30)
    assert resid < 1e-10


def test_link_estimation_noise_free(poses):
    from arm_calib.calibrate import IDENTIFIABLE_LINK_PARAMS, OBSERVABLE_OFFSET_JOINTS
    from arm_calib.evaluate_grasp import equivalent_kinematics
    from arm_calib.scene import random_kinematics

    truth = random_truth(np.random.default_rng(13))
    truth.kin = random_kinematics(np.random.default_rng(5))
    frames = synthetic_frames(truth, poses, ("A",))
    cal = calibrate(
        frames,
        (truth.W, truth.H),
        joint_sigma_deg=0.4,
        estimate_offsets=OBSERVABLE_OFFSET_JOINTS,
        estimate_links=IDENTIFIABLE_LINK_PARAMS,
    )["ba"]
    off, links, _ = equivalent_kinematics(truth.kin, truth.T_l5_cam, n_q=30)
    assert np.max(np.abs(np.degrees(cal.joint_offset - off))) < 1e-3
    assert np.max(np.abs(cal.link_dpos - links)) < 1e-6  # 1 micrometre
    # JSON round trip keeps the kinematic model.
    back = Calibration.from_json(cal.to_json())
    assert np.allclose(back.fk(poses[0]), cal.fk(poses[0]), atol=1e-12)


def test_servo_model_quantises_and_keeps_persistent_error():
    from arm_calib.closed_loop import STEP_RAD, ServoModel, SimArm

    arm = SimArm(ServoModel(math.radians(0.3), "persistent"), np.random.default_rng(0))
    arm.move(np.radians([10.0, 20.0, 90.0, 30.0, 0.0]))
    e0 = arm.e.copy()
    assert np.allclose(arm.q_cmd / STEP_RAD, np.round(arm.q_cmd / STEP_RAD))
    assert np.max(np.abs(arm.q_enc - arm.q_cmd)) <= STEP_RAD + 1e-12
    arm.move(arm.q_cmd + 0.01)
    assert np.array_equal(arm.e, e0)
    ind = SimArm(ServoModel(math.radians(0.3), "independent"), np.random.default_rng(0))
    ind.move(np.zeros(5))
    e1 = ind.e.copy()
    ind.move(np.zeros(5))
    assert not np.array_equal(ind.e, e1)


@needs_gl
def test_closed_loop_removes_persistent_error():
    """Exact calibration, a large persistent positioning error and no servo deadband: one look and one correction
    at the grasp pose remove most of the error; the open-loop move does not."""
    from arm_calib.closed_loop import ServoModel, SimArm, approach

    truth = random_truth(np.random.default_rng(6))
    cal = Calibration(truth.K, truth.dist, truth.T_l5_cam, truth.boards, "truth")
    r = WristCamRenderer(truth)
    P = truth.boards["A"][:3, 3] + truth.boards["A"][:3, :3] @ np.array([0.13, 0.08, 0.0])
    P[2] = 0.03
    arm = SimArm(ServoModel(math.radians(1.0), "persistent", deadband_steps=0.0), np.random.default_rng(2))
    arm.move(np.zeros(5))
    res = approach(r, truth, cal, arm, P, 0.03, P.copy(), 0.0, 2, 0.2, np.random.default_rng(3))
    r.close()
    assert res["pnp_fail"] == 0
    assert res["err"][0] > 2.0  # open loop: the persistent error
    assert res["err"][-1] < 0.6 * res["err"][0] and res["err"][-1] < 1.5


def test_only_tool_axis_link_shift_is_invisible_to_the_landing():
    """A calibration that knows the identifiable equivalent exactly lands the tool off only by the link5 shift
    along the roll (tool) axis, which no eye-in-hand view can see: the hand-eye absorbs it."""
    from arm_calib.evaluate_grasp import equivalent_kinematics, ik_vertical
    from arm_calib.geometry import Kinematics, inv
    from arm_calib.relocalize import tcp_position
    from arm_calib.scene import random_kinematics

    truth = random_truth(np.random.default_rng(1001))
    kin = Kinematics(np.zeros(5), random_kinematics(np.random.default_rng(9)).link_dpos)
    g: dict = {}
    off, links, _ = equivalent_kinematics(kin, truth.T_l5_cam, n_q=30, gauge=g)
    model = Kinematics(off, links)
    Wi = inv(g["W"])
    for P in (np.array([0.2, 0.0, 0.0]), np.array([0.25, 0.05, 0.03])):
        q, _ = ik_vertical(Wi[:3, :3] @ P + Wi[:3, 3], model)
        err = tcp_position(fk_link5(q, kin)) - P
        assert np.allclose(err, [0, 0, kin.link_dpos[5, 1]], atol=1e-7)  # link5 y = along the roll axis, up/down
