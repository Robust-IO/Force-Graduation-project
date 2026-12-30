"""Offline tool-0 FR5 joint predictions from an explicitly anchored simulation episode."""

import argparse
import json
import math
import sys
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import zarr

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "机械臂运动控制"))
from internal.fr5_prediction import joints, numbers, wrap

DH_SOURCE = "https://fairino-doc-zhs.readthedocs.io/3.9.2/CobotsManual/robot_brief_introduction.html#id5"


def rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def transform(rotation, translation):
    value = np.eye(4)
    value[:3, :3], value[:3, 3] = rotation, translation
    return value


def forward(joint_degrees):
    """Standard DH cross-check of the shared analytical inverse, output in metres."""
    value = np.eye(4)
    a = [0, -0.425, -0.395, 0, 0, 0]
    d = [0.152, 0, 0, 0.102, 0.102, 0.100]
    alpha = [math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0]
    for angle, link, offset, twist in zip(joint_degrees, a, d, alpha, strict=True):
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        ca, sa = math.cos(twist), math.sin(twist)
        value = value @ np.array(
            [[c, -s * ca, s * sa, link * c], [s, c * ca, -c * sa, link * s], [0, sa, ca, offset], [0, 0, 0, 1]]
        )
    return value


def map_trajectory(
    positions, quaternions, timestamps, tcp_anchor, insertion_xy, anchor_sample=0, flange_height_m=0.162
):
    positions, quaternions = np.asarray(positions, dtype=float), np.asarray(quaternions, dtype=float)
    timestamps = np.asarray(timestamps, dtype=float).reshape(-1)
    count = len(timestamps)
    if (
        count < 1
        or positions.shape != (count, 3)
        or quaternions.shape != (count, 4)
        or not all(np.isfinite(a).all() for a in (positions, quaternions, timestamps))
        or (np.diff(timestamps) <= 0).any()
    ):
        raise ValueError("轨迹需要长度一致的有限 XYZ、wxyz、严格递增秒时间戳")
    if (
        type(anchor_sample) is not int
        or not 0 <= anchor_sample < count
        or not math.isfinite(flange_height_m)
        or flange_height_m <= 0
    ):
        raise ValueError("锚点样本索引或法兰高度无效")
    if not np.allclose(np.linalg.norm(quaternions, axis=1), 1, atol=1e-7, rtol=0):
        raise ValueError("仿真四元数必须归一化")
    if np.max(np.abs(quaternions[:, 1:3])) > 1e-7:
        raise ValueError("本解析分支只支持世界 Z 轴偏航，仿真出现了倾斜姿态")
    tcp_anchor = numbers(tuple(float(x) for x in tcp_anchor), 6)
    if abs(wrap(tcp_anchor[3] - 180)) > 1e-6 or abs(wrap(tcp_anchor[4])) > 1e-6:
        raise ValueError("共享解析逆解要求工具 0 的 Rx=±180°、Ry=0°")
    direction = np.array(insertion_xy, dtype=float, copy=True)
    if direction.shape != (2,) or not np.isfinite(direction).all():
        raise ValueError("插入方向应为基坐标 XY 平面内的非零有限向量")
    length = math.hypot(*direction)
    if not math.isfinite(length) or length < 1e-12:
        raise ValueError("插入方向应为基坐标 XY 平面内的非零有限向量")
    direction /= length
    # World +Y is insertion and +Z is up. The explicit direction fixes world yaw.
    base_world_rotation = np.array(
        [[direction[1], direction[0], 0], [-direction[0], direction[1], 0], [0, 0, 1.0]]
    )
    base_world = transform(
        base_world_rotation, np.asarray(tcp_anchor[:3]) / 1000 - base_world_rotation @ positions[anchor_sample]
    )
    yaw = np.unwrap(2 * np.arctan2(quaternions[:, 3], quaternions[:, 0]))
    tool_anchor_rotation = rotation_z(math.radians(tcp_anchor[5])) @ np.diag([1.0, -1.0, -1.0])
    stage_tool = transform(
        (base_world_rotation @ rotation_z(yaw[anchor_sample])).T @ tool_anchor_rotation, [0, 0, flange_height_m]
    )
    tcp = np.zeros((count, 6))
    tcp[:, :3] = (positions @ base_world_rotation.T + base_world[:3, 3]) * 1000
    tcp[:, 3] = 180
    tcp[:, 5] = tcp_anchor[5] + np.rad2deg(yaw - yaw[anchor_sample])
    predicted = np.asarray([joints(tuple(float(x) for x in row[:3]), float(row[5])) for row in tcp])
    if count > 1 and np.max(np.abs(np.diff(predicted, axis=0))) >= 180:
        raise ValueError("轨迹跨越解析关节分支，不能作为连续关节预测")
    base_tool = np.array(
        [
            transform(rotation_z(math.radians(row[5])) @ np.diag([1.0, -1.0, -1.0]), row[:3] / 1000)
            for row in tcp
        ]
    )
    fk = np.array([forward(row) for row in predicted])
    position_error = np.linalg.norm(fk[:, :3, 3] - base_tool[:, :3, 3], axis=1) * 1000
    relative = np.einsum("nji,njk->nik", fk[:, :3, :3], base_tool[:, :3, :3])
    angle_error = np.rad2deg(np.arccos(np.clip((np.trace(relative, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    if position_error.max() > 1e-5 or angle_error.max() > 1e-4:
        raise RuntimeError("解析逆解与 DH 正解回算不一致")
    arrays = {
        "timestamp": timestamps,
        "joint_positions_deg": predicted,
        "joint_positions_rad": np.deg2rad(predicted),
        "tcp_pose_mm_deg": tcp,
        "T_base_tool": base_tool,
    }
    registration = {
        "T_base_world": base_world.tolist(),
        "T_stage_tool": stage_tool.tolist(),
        "anchor_sample": anchor_sample,
        "anchor_timestamp_s": float(timestamps[anchor_sample]),
        "anchor_tcp_mm_deg": list(tcp_anchor),
        "anchor_world_flange_m": positions[anchor_sample].tolist(),
        "insertion_direction_base_xy_unit": direction.tolist(),
        "flange_height_from_stage_m": flange_height_m,
        "validation": {
            "samples": count,
            "max_fk_translation_error_mm": float(position_error.max()),
            "max_fk_rotation_error_deg": float(angle_error.max()),
        },
    }
    return arrays, registration


def export(episode, output, tcp_anchor, insertion_xy, anchor_kind, anchor_sample=0):
    if anchor_kind not in ("assumed", "measured"):
        raise ValueError("锚点必须明确标注 assumed 或 measured")
    source = episode if episode.name == "control.zarr" else episode / "control.zarr"
    episode_folder = source.parent
    if output.resolve().is_relative_to(source.resolve()):
        raise ValueError("输出目录不能位于输入 control.zarr 内部")
    metadata = json.loads((episode_folder / "episode.json").read_text())
    if metadata.get("schema") != "horizontal_usb.v1":
        raise ValueError("只支持 horizontal_usb.v1 轨迹")
    wrist = metadata["dimensions"]["wrist"]
    height = (wrist["plate_to_grip"] + wrist["plate"] + sum(wrist["sensor_slices"])) / 1000
    source_data = zarr.open_group(str(source), mode="r")["data"]
    arrays, registration = map_trajectory(
        source_data["eef_pos"][:],
        source_data["eef_quat_wxyz"][:],
        source_data["timestamp"][:],
        tcp_anchor,
        insertion_xy,
        anchor_sample,
        height,
    )
    registration.update(
        schema="fr5_offline_registration.v1",
        status="assumed" if anchor_kind == "assumed" else "manual_anchor_unvalidated",
        created_utc=datetime.now(UTC).isoformat(),
        source_episode=str(episode_folder.resolve()),
        transform_convention="T_parent_child, column vectors, metres",
        anchor_kind=anchor_kind,
        stage_frame="grip center, +X right, +Y insertion, +Z up, dynamic world yaw from eef_quat_wxyz",
        tool_frame="FR5 tool 0 flange, Rx=180 Ry=0 branch",
        joint_source="analytical_prediction_not_robot_measurement",
        dh_source=DH_SOURCE,
        assumptions=[
            "scene world Z is parallel to robot base Z",
            "explicit insertion direction defines world +Y in robot base XY",
            "anchor pairs this exact simulated sample with the supplied tool-0 pose",
            "fixed stage-to-tool transform uses estimated wrist stack height",
            "nominal FR5 DH and one elbow-up inverse branch",
        ],
        limitations=[
            "no measured scene registration unless independently validated",
            "no robot joint limits, collision, dynamics or controller checks",
            "not a robot command trajectory or real joint telemetry",
        ],
    )
    output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(output / "kinematics.npz", **arrays)
    with (output / "registration.json").open("x") as stream:
        json.dump(registration, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    return registration


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path, help="episode 目录或其中的 control.zarr")
    parser.add_argument("--output", type=Path, required=True, help="新输出目录，拒绝覆盖")
    parser.add_argument(
        "--tcp",
        type=float,
        nargs=6,
        required=True,
        metavar=("X", "Y", "Z", "RX", "RY", "RZ"),
        help="对应锚点的工具0基座位姿，mm/deg",
    )
    parser.add_argument(
        "--insertion-direction",
        type=float,
        nargs=2,
        required=True,
        metavar=("DX", "DY"),
        help="场景 +Y 在机器人基座 XY 中的方向",
    )
    parser.add_argument("--anchor-kind", choices=("assumed", "measured"), required=True)
    parser.add_argument("--anchor-sample", type=int, default=0)
    args = parser.parse_args()
    result = export(
        args.episode, args.output, args.tcp, args.insertion_direction, args.anchor_kind, args.anchor_sample
    )
    print(
        json.dumps(
            {"output": str(args.output), "status": result["status"], "validation": result["validation"]},
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
