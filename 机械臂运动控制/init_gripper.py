"""Explicit EPG initialization. The fingers can travel the entire stroke."""
import time

from internal import gripper
from internal.relative_control import IP, check_robot


def initialize():
    print("初始化会让夹爪自行开合寻位，可能释放工件。清空夹持区，确保手指和工件已移开。")
    if input("确认后输入 INIT 并回车，其他输入退出 > ") != "INIT":
        return
    with gripper.connect() as port:
        gripper.read(port)
        state = gripper.read(port)
        if state.ready:
            print("夹爪已经使能，未发送命令")
            return
        if state.status or state.fault:
            raise RuntimeError(f"状态异常，拒绝初始化 {state}")
        check_robot(IP)
        gripper.write(port, 1)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            time.sleep(0.1)
            state = gripper.read(port)
            if state.fault:
                raise RuntimeError(f"夹爪故障 0x{state.fault:02x}")
            if state.ready:
                print(state.display())
                return
        raise TimeoutError("未确认初始化完成，请检查夹爪")


if __name__ == "__main__":
    initialize()
