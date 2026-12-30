"""保留当前法兰中心 XYZ 和已标定的 Rz，将竖直朝下的位姿设为新起点。默认只读预检。"""
import argparse
import json
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
import xmlrpc.client

import reset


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


def set_start_pose(live=False, *, fixed_tool=False):
    initial = reset.read_start()
    yaw_zero = reset.vector(json.loads(reset.START.read_text())["tcp"])[5]
    goal = (*initial[0][:3], 180.0, 0.0, yaw_zero)
    with xmlrpc.client.ServerProxy(f"http://{reset.IP}:20003") as robot:
        target, duration, joints = reset.solve_path(*initial[:2], goal, robot)
    print("ServoJ 当前 TCP", initial[0], "\n新起点 TCP", goal, "\n目标关节角", joints,
          f"\n路径预检通过，预计指令时间 {duration:.2f} 秒", flush=True)
    if not live:
        print("仅预检，未更新起点或发送运动命令")
        return
    reset.verify_unchanged(initial, reset.read_start())
    save_start(goal, joints)
    end = "固定夹具，只检查夹爪状态，不闭合" if fixed_tool else f"停稳后以力码 {reset.gripper.CLOSE_FORCE} 闭合夹爪，接触即完成"
    print(f"新起点已保存至 {reset.START}，{end}", flush=True)
    try:
        reset.reset_live(initial, target, duration, fixed_tool=fixed_tool)
    except BaseException:
        print("复位未完成。新起点已保存，请检查机器人位姿和夹爪状态。", flush=True)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="更新起点并调整姿态，停稳后闭合夹爪，接触即完成")
    parser.add_argument("--fixed-tool", action="store_true", help="仍检查夹爪就绪和静止状态，停稳后不闭合")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    args = parser.parse_args()
    set_start_pose(args.live, fixed_tool=args.fixed_tool)
