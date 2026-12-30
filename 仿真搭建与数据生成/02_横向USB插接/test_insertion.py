"""Offline checks. No real-time robot or camera modules."""

import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest
import zarr
from episodes import N, drive, run, save
from render import (
    add_camera,
    camera_config,
    distortion_map,
    frame_indices,
    overscan,
    render_frame,
    restore,
    with_cameras,
)
from scene import FIRST, FLANGE, HERE, PORT_Z, SEATED, D, initialize, scene_xml
from validate import load_test, scan


def test_dimensions_and_stops():
    h, r, t = (D[key] for key in ("hub", "rack", "table"))
    assert h["height"] == h["top_gap"] + D["socket"]["height"] + h["bottom_gap"]
    assert t["depth"] == t["front_clear"] + r["depth"]
    assert (PORT_Z, FIRST, SEATED, FLANGE) == (191.0, 4.5, 10.5, 162.0)
    m = mj.MjModel.from_xml_string(scene_xml())
    d = initialize(m)
    assert np.allclose(m.opt.gravity, [0, 0, -9.81])
    assert np.allclose(
        [d.site(f"entry_{j}").xpos for j in range(3)],
        np.array([[-23, 0, 191], [0, 0, 191], [23, 0, 191]]) * 0.001,
    )
    assert m.joint("plug_free").type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.neq == 0
    for kwargs in ({"protrusion": 11}, {"protrusion": 20.01}, {"port": 3}, {"clearance": -0.01}):
        with pytest.raises(ValueError):
            scene_xml(**kwargs)


def test_collision_clearance():
    for c, vertical in ((0.0, [0.05]), (0.1, [-0.05, -0.025, 0.0, 0.025, 0.05])):
        rows = scan(c)

        def usable(axis, depth, rows=rows):
            return [r["offset_mm"] for r in rows if r["depth_mm"] == depth and r["axis"] == axis and r["clear"]]

        assert usable("z", 9) == vertical
        assert usable("x", 2)[::16] == [-0.2, 0.2]
    assert not any(r["clear"] for r in scan(flipped=True) if r["depth_mm"] == 9)


def test_sensor_sign_and_origin():
    response = load_test()
    assert 8.9 < response["rest"][2] < 9.0


@pytest.mark.parametrize("port,reach", [(0, 12.0), (1, 17.0), (2, 20.0)])
def test_dynamic_insertion(port, reach):
    _, log, _, s = run("direct", reach, port)
    assert s["success"] and s["physics_ok"] and s["retries"] == 0
    assert abs(s["first_spring_depth_mm"] - FIRST) < 0.12
    assert abs(s["final_tip_mm"][1] - SEATED) < 0.02
    assert s["min_pads"] == 2 and s["max_slip_mm"] < 0.10
    assert np.all(np.diff(log["timestamp"]) > 0)


def test_feedback_only_and_torque_ablation():
    # Same wrench history except untrusted Tz. Axial-only search must be identical.
    a, b = drive(8, "axial"), drive(8, "axial")
    next(a)
    next(b)
    for j in range(260):
        force = 1.5 if j == 127 else 0.0
        cmd_a = a.send(np.array([0, force, 0, 0, 0, 0.03]))
        cmd_b = b.send(np.array([0, force, 0, 0, 0, -0.03]))
        assert cmd_a[0] == cmd_b[0]
        np.testing.assert_array_equal(cmd_a[1], cmd_b[1])
    assert cmd_a[0] == "retry"
    _, _, _, reverse = run("flipped")
    assert not reverse["success"] and reverse["max_depth_mm"] < 2.6
    _, _, _, failure = run("blocked")
    assert failure["physics_ok"] and not failure["success"] and failure["final_tip_mm"][1] < -1
    _, _, _, recovered = run("retry", offset=-0.92, search="moment")
    assert recovered["physics_ok"] and recovered["success"] and recovered["retries"] == 3


def test_causal_storage_and_replay(tmp_path):
    episode = run("adjust")
    xml, log, commands, summary = episode
    assert summary["success"] and summary["retries"] == 1
    other = run("adjust")
    for k in ("qpos", "wrist_wrench_raw", "phase"):
        np.testing.assert_array_equal(log[k], other[1][k])
    folder = tmp_path / "episode"
    save(folder, episode)
    with pytest.raises(FileExistsError):
        save(folder, episode)
    stored = zarr.open_group(str(folder / "control.zarr"), mode="r")["data"]
    assert len(commands) * N == len(log["qpos"])
    np.testing.assert_allclose(stored["timestamp"][:, 0], np.arange(len(commands)) / 125, atol=1e-10)
    np.testing.assert_allclose(stored["delta_xyz_rz_mm_deg"][:], commands)
    np.testing.assert_allclose(stored["wrist_wrench_raw"][1:], log["wrist_wrench_raw"][N - 1 : -1 : N])
    np.testing.assert_allclose(
        stored["wrist_wrench_processed"][1:],
        log["wrist_wrench_raw"][:-N].reshape(-1, N, 6).mean(axis=1) - log["tare"],
        atol=1e-10,
    )
    assert np.all(stored["wrench_timestamp"][:] < stored["timestamp"][:])
    times, indices = frame_indices(log["timestamp"])
    assert np.allclose(np.diff(times), 1 / 30) and set(np.diff(indices)) == {33, 34}
    assert np.max(np.abs(log["timestamp"][indices] - times)) < 0.001
    cfg = camera_config()
    cfg["cameras"]["camera_0"]["T_stage_camera"][0][3] += 0.01
    m = mj.MjModel.from_xml_string(with_cameras(xml, cfg, [0, 0, 0.191]))
    d = mj.MjData(m)
    for i in indices[::7]:
        restore(m, d, log, i)
        assert np.allclose(d.site("tip").xpos * 1000 - [0, 0, PORT_Z], log["tip_error_mm"][i], atol=1e-8)
    assert m.ncam == 4


def test_optical_projection_and_lens():
    root = ET.fromstring(
        '<mujoco><visual><headlight ambient="1 1 1" diffuse="0 0 0" specular="0 0 0"/></visual>'
        '<worldbody><geom type="box" pos=".045 .025 .2" size=".0017 .0017 .00001" rgba="1 0 0 1"/></worldbody></mujoco>'
    )
    k = [[700.0, 0, 324.5], [0, 450.0, 256.95], [0, 0, 1]]
    add_camera(root.find("worldbody"), "point", np.eye(4), k)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(model)
    mj.mj_forward(model, d)
    with mj.Renderer(model, 480, 640) as renderer:
        img = render_frame(renderer, d, "point")
    y, x = np.indices(img.shape[:2])
    weights = img[:, :, 0].astype(float) - img[:, :, 2]
    np.testing.assert_allclose(
        [(weights * x).sum() / weights.sum(), (weights * y).sum() / weights.sum()], [482.0, 313.2], atol=0.25
    )
    cam = camera_config()["cameras"]["camera_2"]
    warp = distortion_map(cam)
    assert warp.shape == (2, 480, 640)
    assert np.linalg.norm(warp[:, 0, 0]) > 1
    pad = overscan({"camera_2": warp, "camera_0": None})
    assert pad == 6 and warp.min() + pad >= 0
    assert (warp[0].max() < 479 + pad) and (warp[1].max() < 639 + pad)
    root.find("worldbody").remove(root.find("worldbody/camera"))
    ET.SubElement(root.find("visual"), "global", offwidth=str(640 + 2 * pad), offheight=str(480 + 2 * pad))
    add_camera(root.find("worldbody"), "point", np.eye(4), k, pad)
    padded = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(padded)
    mj.mj_forward(padded, data)
    with mj.Renderer(padded, 480 + 2 * pad, 640 + 2 * pad) as renderer:
        optical = render_frame(renderer, data, "point")
    assert optical.shape == img.shape
    np.testing.assert_allclose(optical, img, atol=1)


def test_camera_replacement(tmp_path):
    cams = json.loads((HERE / "cameras.json").read_text())["cameras"]
    for name, c in cams.items():
        c["status"] = "candidate_handeye_passed_holdout"
        c["T_base_camera" if name == "camera_2" else "T_tool_camera"] = np.eye(4).tolist()
    file = tmp_path / "candidate.json"
    file.write_text(json.dumps({"cameras": cams}))
    frame = np.eye(4)
    frame[:3, 3] = [0.05, 0.02, -0.03]
    reg = tmp_path / "registration.json"
    reg.write_text(json.dumps({"T_stage_tool": frame.tolist(), "T_base_world": frame.tolist()}))
    updated = camera_config(calibration=file, registration=reg)["cameras"]
    np.testing.assert_allclose(updated["camera_0"]["T_stage_camera"], frame)
    np.testing.assert_allclose(updated["camera_2"]["T_world_camera"], np.linalg.inv(frame))
    hd = cams["camera_2"]
    small_matrix = hd["K"]
    hd.update(
        image_size=[1280, 720],
        mount="base",
        optical_frame="x_right_y_down_z_forward",
        K=[[650.0, 0, 630], [0, 650.0, 351], [0, 0, 1]],
        status="candidate_base_camera_passed_holdout",
    )
    file.write_text(json.dumps({"cameras": cams}))
    global_cam = camera_config(calibration=file, registration=reg)["cameras"]["camera_2"]
    assert global_cam["K"] == small_matrix
    assert global_cam["image_size"] == [640, 480]
    np.testing.assert_allclose(global_cam["T_world_camera"], np.linalg.inv(frame))
    cams["camera_0"]["serial"] = "wrong"
    file.write_text(json.dumps({"cameras": cams}))
    with pytest.raises(ValueError, match="不匹配"):
        camera_config(calibration=file, registration=reg)


def test_measured_stereo_pair_is_used_by_default():
    pair = HERE.parent / "03_相机标定" / "双腕相对外参_20261229.json"
    frozen = camera_config()["cameras"]
    applied = camera_config(calibration=pair)["cameras"]
    for name in ("camera_0", "camera_1"):
        np.testing.assert_allclose(applied[name]["T_stage_camera"], frozen[name]["T_stage_camera"], atol=1e-10)
    assert applied["camera_2"] == frozen["camera_2"]


def test_reestimated_intrinsics_and_stereo_use_one_profile():
    pair = HERE.parent / "03_相机标定" / "双腕重估_20261229.json"
    source = json.loads(pair.read_text())
    applied = camera_config(calibration=pair)["cameras"]
    for name in ("camera_0", "camera_1"):
        assert applied[name]["intrinsics_source"] == "charuco"
        assert applied[name]["K"] == source["cameras"][name]["K"]
        assert applied[name]["D"] == source["cameras"][name]["D"]
    assert applied["camera_2"] == camera_config()["cameras"]["camera_2"]
