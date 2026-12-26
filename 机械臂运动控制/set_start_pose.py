"""将当前法兰中心 XYZ 与固定朝向组成新起点。默认只读预检。"""
import argparse
import json
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
import xmlrpc.client

import reset

ORIENTATION = (180.0, 0.0, 142.0)


def save_start(goal, joints):
    data = {"tcp": goal, "joints": joints, "label": "实验起点，工具 0，基坐标系"}
    path = reset.START
    with TemporaryDirectory(dir=path.parent) as tmp:
        staging = Path(tmp) / path.name
        staging.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
        if path.exists():
            backup = staging.with_suffix(".previous.json")
            backup.write_bytes(path.read_bytes())
            backup.replace(path.with_suffix(".previous.json"))
        staging.replace(path)


def set_start_pose(live=False):
    initial = reset.read_start()
    goal = tuple(initial[0][:3]) + ORIENTATION
    with xmlrpc.client.ServerProxy(f"http://{reset.IP}:20003") as robot:
        target, duration, joints = reset.solve_path(*initial[:2], goal, robot)
    print("ServoJ 当前 TCP", initial[0], "\n新起点 TCP", goal, "\n目标关节角", joints,
          f"\n路径预检通过，预计指令时间 {duration:.2f} 秒", flush=True)
    if not live:
        print("仅预检，未更新起点或发送运动命令")
        return
    reset.verify_unchanged(initial, reset.read_start())
    save_start(goal, joints)
    print(f"新起点已保存至 {reset.START}，保持夹爪状态", flush=True)
    try:
        reset.move_to_target(initial, target, duration)
    except BaseException:
        print("未确认到位。新起点已保存，请检查设备和实际位姿。", flush=True)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="通过预检后更新起点，并调整机械臂姿态")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    set_start_pose(parser.parse_args().live)
