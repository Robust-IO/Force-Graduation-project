"""Render an existing rollout with replaceable calibrated cameras. Never step dynamics."""

import argparse
import json
import sys
from contextlib import ExitStack
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scene import HERE, vec
from scipy.ndimage import map_coordinates

sys.path.insert(0, str(HERE.parents[1] / "FINEST"))
from benchmark.video_writer import Mp4VideoWriter

FPS = 30
NAMES = ("camera_0", "camera_1", "camera_2")


def transform(value):
    a = np.asarray(value, dtype=float)
    if (
        a.shape != (4, 4)
        or not np.isfinite(a).all()
        or not np.allclose(a[3], [0, 0, 0, 1])
        or not np.allclose(a[:3, :3].T @ a[:3, :3], np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(a[:3, :3]), 1)
    ):
        raise ValueError("期望米单位刚体变换")
    return a


def camera_config(path=HERE / "cameras.json", calibration=None, registration=None):
    config = json.loads(path.read_text())
    cams = config["cameras"]
    if calibration:
        data = json.loads(calibration.read_text())
        reg = json.loads(registration.read_text()) if registration else {}
        relative = "T_camera_0_camera_1" in data
        if relative:
            if data.get("status") not in (
                "relative_pose_for_simulation_only",
                "diagnostic_candidate_requires_physical_validation",
            ):
                raise ValueError("相对姿态应来自拟合结果，不能使用验证报告")
            for key in NAMES[:2]:
                serial = data.get(key + "_asic") or data.get("cameras", {}).get(key, {}).get("serial")
                if serial != cams[key]["serial"]:
                    raise ValueError(f"{key} 双腕设备不匹配")
                source = data.get("cameras", {}).get(key)
                if source and source.get("intrinsics_source") == "charuco":
                    if source["image_size"] != [640, 480]:
                        raise ValueError(f"{key} 腕部内参分辨率不匹配")
                    for field in ("K", "D", "distortion_model", "intrinsics_source"):
                        cams[key][field] = source[field]
            cams["camera_1"]["T_stage_camera"] = (
                transform(cams["camera_0"]["T_stage_camera"]) @ transform(data["T_camera_0_camera_1"])
            ).tolist()
            cams["camera_1"]["source"] = "camera_0 CAD anchor + stereo diagnostic estimate, simulation only"
        for name, cam in () if relative else data["cameras"].items():
            item = cams[name]
            # The D405 was calibrated on its HD color stream. Keep the measured 640x480
            # color intrinsics when applying the same physical camera's rigid transform.
            global_hd = (
                name == "camera_2"
                and cam["image_size"] == [1280, 720]
                and cam.get("mount") == "base"
                and "T_base_camera" in cam
                and item.get("sdk_serial") == cam.get("sdk_serial")
                and cam.get("optical_frame") == "x_right_y_down_z_forward"
            )
            if item["serial"] != cam["serial"] or (not global_hd and cam["image_size"] != [640, 480]):
                raise ValueError(f"{name} 设备或分辨率不匹配")
            status = cam["status"]
            if not status.endswith("_passed_holdout"):
                raise ValueError(f"{name} 未通过标定检查")
            if not global_hd:
                for k in ("K", "D", "distortion_model"):
                    item[k] = cam[k]
            if ("T_tool_camera" in cam or "T_base_camera" in cam) and not reg:
                raise ValueError("绝对外参需要 --registration 指定场景与基座、夹具与法兰的配准")
            if name != "camera_2" and "T_tool_camera" in cam:
                item["T_stage_camera"] = (
                    transform(reg["T_stage_tool"]) @ transform(cam["T_tool_camera"])
                ).tolist()
                item["source"] = "handeye + registration"
            elif name == "camera_2" and "T_base_camera" in cam:
                item["T_world_camera"] = (
                    np.linalg.inv(transform(reg["T_base_world"])) @ transform(cam["T_base_camera"])
                ).tolist()
                item["source"] = "global extrinsics + registration"
                if global_hd:
                    item["extrinsics_image_size"] = cam["image_size"]
            elif name == "camera_1" and cam.get("reference_camera") == "camera_0":
                item["T_stage_camera"] = (
                    transform(cams["camera_0"]["T_stage_camera"]) @ transform(cam["T_reference_camera"])
                ).tolist()
                item["source"] = "camera_0 anchor + measured relative pose"
            elif name == "camera_2" and "T_reference_camera" in cam:
                raise ValueError("全局相机不能沿用固定姿态的相对变换，需要基座外参及场景配准")
        config["calibration"] = str(calibration)
        config["registration_status"] = reg.get("status", "not supplied")
    for name in NAMES:
        c = cams[name]
        k = np.asarray(c["K"], float)
        if (
            c["image_size"] != [640, 480]
            or k.shape != (3, 3)
            or not np.isfinite(k).all()
            or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1])
            or k[0, 1]
            or k[1, 0]
        ):
            raise ValueError("需要 640×480 无斜切针孔相机")
        transform(c["T_world_camera" if name == "camera_2" else "T_stage_camera"])
    return config


def add_camera(parent, name, pose, K, pad=0):
    """OpenCV integer pixel centers, x right, y down, z forward."""
    mat = transform(pose)
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    ET.SubElement(
        parent,
        "camera",
        name=name,
        pos=vec(mat[:3, 3]),
        xyaxes=vec([*mat[:3, 0], *-mat[:3, 1]]),
        resolution=f"{640 + 2 * pad} {480 + 2 * pad}",
        sensorsize=vec([640 + 2 * pad, 480 + 2 * pad], 0.00001),
        focalpixel=vec([fx, fy]),
        principalpixel=vec([319.5 - cx, cy - 239.5]),
    )


def with_cameras(xml, config, entry, pad=0):
    root = ET.fromstring(xml)
    visual = root.find("visual/global")
    visual.set("offwidth", str(640 + 2 * pad))
    visual.set("offheight", str(480 + 2 * pad))
    world = root.find("worldbody")
    stage = world.find("body[@name='stage']")
    for name in NAMES:
        cam = config["cameras"][name]
        fixed = name == "camera_2"
        add_camera(
            world if fixed else stage, name, cam["T_world_camera" if fixed else "T_stage_camera"], cam["K"], pad
        )
    # Observer for human review only. Never added to the three training streams.
    # Peel the near wall only in the review cutaway. RGB training views retain every occluder.
    index = next(
        int(e.get("name")[-1])
        for e in world.findall("body[@name='hub']/site")
        if abs(float(e.get("pos").split()[0]) - entry[0]) < 1e-8
    )
    for geom in world.iter("geom"):
        label = geom.get("name", "")
        near = label.startswith(("left_pad", "shell_x-1", "corner_-1", "type_c"))
        if label.startswith(("bezel_web_", "socket_web_")):
            near = int(label[-1]) <= index
        if label.startswith(("tongue_", "trace_", "back_", "spring_")):
            near = int(label.split("_")[1]) < index
        if near:
            geom.set("group", "5")
    target = np.array(entry) + [0, -0.006, 0]
    eye = target + [-0.049, -0.002, 0.0015]
    axis = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(axis, [0, 0, 1])
    right /= np.linalg.norm(right)
    fovy = 2 * np.rad2deg(np.arctan(np.tan(np.deg2rad(17)) * (480 + 2 * pad) / 480))
    ET.SubElement(
        world,
        "camera",
        name="review",
        pos=vec(eye),
        xyaxes=vec([*right, *np.cross(right, axis)]),
        fovy=str(fovy),
    )
    return ET.tostring(root, encoding="unicode")


def distortion_map(cam):
    """Distorted output pixel -> ideal source. Match librealsense 2.59.2 for D405."""
    coeff = np.asarray(cam["D"], float)
    if not np.isfinite(coeff).all() or coeff.size not in (0, 4, 5):
        raise ValueError("仅支持 0/4/5 参数畸变")
    if not np.any(coeff):
        return None
    model = cam["distortion_model"]
    if model not in ("inverse_brown_conrady", "opencv_brown", "brown_conrady"):
        raise ValueError("未知畸变模型")
    k1, k2, p1, p2, k3 = np.pad(coeff, (0, 5 - coeff.size))
    K = np.array(cam["K"])
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    v, u = np.mgrid[:480, :640]
    x0, y0 = (u - cx) / fx, (v - cy) / fy
    x, y = x0, y0
    for _ in range(10):
        r2 = x * x + y * y
        factor = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        a, b = (x * factor, y * factor) if model == "inverse_brown_conrady" else (x, y)
        x = (x0 - 2 * p1 * a * b - p2 * (r2 + 2 * a * a)) / factor
        y = (y0 - 2 * p2 * a * b - p1 * (r2 + 2 * b * b)) / factor
    coords = np.array([y * fy + cy, x * fx + cx])
    if not np.isfinite(coords).all():
        raise ValueError("畸变逆解不收敛")
    return coords


def overscan(warps):
    extra = 0.0
    for uv in warps.values():
        if uv is not None:
            extra = max(extra, -uv.min(), uv[0].max() - 479, uv[1].max() - 639)
    if extra > 256:
        raise ValueError("畸变映射超出合理视场，请检查内参")
    return int(np.ceil(extra))


def render_frame(renderer, d, name, warp=None):
    option = mj.MjvOption()
    option.geomgroup[:] = 1
    if name == "review":
        option.geomgroup[5] = 0
    renderer.update_scene(d, camera=name, scene_option=option)
    pixels = renderer.render()
    pad = (renderer.width - 640) // 2
    if warp is not None:
        source = warp + pad
        pixels = np.stack([map_coordinates(pixels[:, :, i], source, order=1) for i in range(3)], axis=-1)
    elif pad:
        pixels = pixels[pad : pad + 480, pad : pad + 640]
    return pixels


def restore(m, d, log, i):
    for field in ("qpos", "qvel", "qacc_warmstart", "ctrl"):
        getattr(d, field)[:] = log[field][i]
    d.time = float(log["time_origin_s"]) + log["timestamp"][i]
    mj.mj_forward(m, d)
    if not np.allclose(d.sensordata, log["wrist_wrench_raw"][i], atol=1e-7, rtol=1e-7):
        raise ValueError(f"第 {i} 个物理步回放力不一致，检查 MuJoCo 版本或场景文件")


def frame_indices(timestamps):
    # Last available physics sample at each nominal RGB time, with roundoff tolerance.
    times = np.arange(int(np.floor(timestamps[-1] * FPS + 1e-8)) + 1) / FPS
    return times, np.searchsorted(timestamps, times + 1e-10, side="right") - 1


def overlay(frames, log, i, meta, fonts):
    canvas = Image.new("RGB", (1280, 1080), "#0e1821")
    draw = ImageDraw.Draw(canvas)
    for name, title, x, y in (
        ("review", "01   CUTAWAY", 0, 0),
        ("camera_2", "02   GLOBAL   /   D405", 640, 0),
        ("camera_0", "03   FRONT   /   D435i", 0, 480),
        ("camera_1", "04   REAR   /   D435i", 640, 480),
    ):
        canvas.paste(Image.fromarray(frames[name]), (x, y))
        draw.rectangle((x + 12, y + 12, x + 243, y + 42), fill="#112331")
        draw.text((x + 23, y + 17), title, font=fonts[0], fill="#e1eef2")
    depth = log["tip_error_mm"][:, 1]
    force = log["wrist_wrench_raw"][:, 1] - log["tare"][1]
    t = log["timestamp"][i]
    phase = meta["phases"][log["phase"][i]].upper()
    draw.text((20, 977), f"USB-A    /    {phase}", font=fonts[1], fill="#e6edf2")
    draw.text(
        (20, 1022),
        f"{t:.2f} s      PORT {meta['port']}      {meta['protrusion_mm']:.1f} mm",
        font=fonts[0],
        fill="#9cb8cd",
    )
    for j, (values, low, high, label, unit, color) in enumerate(
        [
            (depth, -8, 11, "DEPTH", "mm", "#66d7cb"),
            (force, -0.5, max(2.5, force.max()), "AXIAL", "N", "#efbb71"),
        ]
    ):
        left = 336 + j * 470
        draw.text((left, 979), label, font=fonts[0], fill=color)
        draw.text((left, 1013), f"{values[i]:+.2f} {unit}", font=fonts[1], fill="#e6edf2")
        a, b = left + 170, left + 447
        x = np.linspace(a, b, len(values))
        y = 1057 - (values - low) / (high - low) * 78
        draw.line((a, 1057, b, 1057), fill="#435866")
        idx = np.linspace(0, len(x) - 1, 900, dtype=int)
        draw.line(list(zip(x[idx], y[idx])), fill="#405464", width=2)
        idx = idx[idx <= i]
        if len(idx) > 1:
            draw.line(list(zip(x[idx], y[idx])), fill=color, width=3)
        draw.ellipse((x[i] - 4, y[i] - 4, x[i] + 4, y[i] + 4), fill=color)
    return np.asarray(canvas)


def render(folder, out, config, preview=False):
    meta = json.loads((folder / "episode.json").read_text())
    if meta["mujoco"] != mj.__version__:
        raise ValueError("请使用与采集时一致的 MuJoCo 版本")
    with np.load(folder / "physics.npz", allow_pickle=False) as data:
        log = dict(data)
    xml = (folder / "scene.xml").read_text()
    base = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(base)
    mj.mj_forward(base, d)
    entry = d.site(f"entry_{meta['port']}").xpos
    warps = {name: distortion_map(config["cameras"][name]) for name in NAMES}
    pad = overscan(warps)
    xml = with_cameras(xml, config, entry, pad)
    model = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(model)
    times, idx = frame_indices(log["timestamp"])
    out.mkdir(parents=True, exist_ok=False)
    (out / "view.xml").write_text(xml)
    try:
        fonts = [ImageFont.truetype("DejaVuSans.ttf", 16), ImageFont.truetype("DejaVuSans.ttf", 23)]
    except OSError:
        fonts = [ImageFont.load_default(size=s) for s in (16, 23)]
    with ExitStack() as stack:
        renderer = stack.enter_context(mj.Renderer(model, 480 + 2 * pad, 640 + 2 * pad))
        writers = {}
        if not preview:
            for name in (*NAMES, "overview"):
                writer = Mp4VideoWriter.create_h264(FPS, crf=16, thread_count=2)
                writer.start(out / (name + ".mp4"))
                stack.callback(writer.stop)
                writers[name] = writer
        select = [0, len(idx) // 2, len(idx) - 1] if preview else range(len(idx))
        for frame in select:
            i = idx[frame]
            restore(model, d, log, i)
            images = {name: render_frame(renderer, d, name, warps.get(name)) for name in (*NAMES, "review")}
            images["overview"] = overlay(images, log, i, meta, fonts)
            if frame in (0, len(idx) // 2, len(idx) - 1):
                Image.fromarray(images["overview"]).save(out / f"frame_{frame:04d}.png")
            for name, writer in writers.items():
                writer.write_frame(images[name])
    np.savez(
        out / "frame_times.npz",
        nominal_s=times[select],
        physics_index=idx[select],
        timestamp_s=log["timestamp"][idx[select]],
    )
    (out / "render.json").write_text(
        json.dumps(
            {
                "preview": preview,
                "count": len(select),
                "fps": FPS,
                "overscan_pixels": pad,
                "color": "rgb",
                "cameras": config,
                "inputs": str(folder.resolve()),
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    print(out, len(select), "frames per view", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("episode", type=Path)
    p.add_argument("--output", type=Path)
    p.add_argument("--cameras", type=Path, default=HERE / "cameras.json")
    p.add_argument("--calibration", type=Path)
    p.add_argument("--registration", type=Path)
    p.add_argument("--preview", action="store_true")
    p.add_argument("--batch", action="store_true", help="逐个渲染验证目录内的回合，已有同配置成品跳过")
    args = p.parse_args()
    cfg = camera_config(args.cameras, args.calibration, args.registration)
    if args.batch:
        folders = sorted(item.parent for item in args.episode.glob("*/episode.json"))
        if not folders:
            p.error("批量输入路径下没有回合")
    else:
        folders = [args.episode]
    for folder in folders:
        out = folder / ("preview" if args.preview else "rgb")
        if args.output is not None:
            out = args.output / folder.name if args.batch else args.output
        if args.batch and (out / "render.json").is_file():
            record = json.loads((out / "render.json").read_text())
            if (
                "overscan_pixels" not in record
                or record["cameras"] != cfg
                or record["preview"] != args.preview
                or record["inputs"] != str(folder.resolve())
            ):
                p.error(f"{out} 已有其他输入或配置，请用 --output 指定新的输出根目录")
            if not args.preview and not all((out / (name + ".mp4")).is_file() for name in (*NAMES, "overview")):
                p.error(f"{out} 视频不完整，请选择新的输出根目录")
            continue
        render(folder, out, cfg, args.preview)


if __name__ == "__main__":
    main()
