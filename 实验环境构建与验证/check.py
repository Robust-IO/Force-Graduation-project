"""FR5 V3.9.3 and Linux RealSense smoke test. No robot commands."""
from pathlib import Path
import socket
import subprocess
import sys
import tempfile

from internal.fr5 import IP, frame


def robot(ip):
    print(f"FR5 {ip}:20004", flush=True)
    with socket.create_connection((ip, 20004), timeout=3) as sock, sock.makefile('rb') as stream:
        first, old, _ = frame(stream)
        last, vectors, active = frame(stream)
    if first == last:
        raise ValueError("帧计数未更新")
    print(f"帧计数 {first} -> {last}，ft_sensor_active={active}")
    for label, v in zip(("关节角 °", "TCP 位姿", "六维力原始值", "六维力参考系值"), vectors):
        print(label, [round(x, 6) for x in v])
    if not active or not any(vectors[2]):
        print("六维力未激活或原始值全零，无法确认有效测量")
        return False
    print("两帧原始力是否变化", old[2] != vectors[2])
    return True


def cameras(helper):
    seen = []
    for dev in sorted(Path('/sys/class/video4linux').glob('video*')):
        interface = (dev / 'device').resolve()
        if not interface.name.endswith(':1.0') or (dev / 'index').read_text().strip() != '0':
            continue
        usb = interface.parent
        if not (usb / 'idVendor').exists() or (usb / 'idVendor').read_text().strip() != '8086':
            continue
        model = {'0b3a': 'D435i', '0b5b': 'D405'}.get((usb / 'idProduct').read_text().strip())
        if not model:
            continue
        node = '/dev/' + dev.name
        print(model, (usb / 'serial').read_text().strip(), node, flush=True)
        for imu in sorted(Path('/sys/bus/iio/devices').glob('iio:device*')):
            if usb not in imu.resolve().parents:
                continue
            for scale in imu.glob('in_*_scale'):
                key = scale.name.removesuffix('_scale')
                try:
                    factor = float(scale.read_text())
                    offset = int((imu / (key + '_offset')).read_text())
                    print(key, [round((int((imu / f'{key}_{a}_raw').read_text()) + offset)
                                      * factor, 5) for a in 'xyz'], flush=True)
                except (OSError, ValueError) as exc:
                    print("IMU", exc)
        try:
            subprocess.run([helper, node], check=True, timeout=8)
            seen.append(model)
        except (OSError, subprocess.SubprocessError) as exc:
            print("深度读取失败", exc, flush=True)
    return sorted(seen) == ['D405', 'D435i', 'D435i']


if __name__ == '__main__':
    try:
        arm_ok = robot(sys.argv[1] if len(sys.argv) > 1 else IP)
    except (OSError, ValueError) as error:
        print("机械臂及六维力读取失败", error)
        arm_ok = False
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / 'depth'
        subprocess.run(['gcc', '-Wall', '-Wextra', Path(__file__).parent / 'internal' / 'depth.c',
                        '-o', binary], check=True)
        depth_ok = cameras(binary)
        if not depth_ok:
            print("未能从全部三台相机读取非零深度帧")
    sys.exit(0 if arm_ok and depth_ok else 1)
