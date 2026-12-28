"""Bounded EPG position following. The caller owns serial access and interlocks."""
import math
from time import monotonic

from internal import gripper

PERIOD = .05
STEP = 3
DEADBAND = 2
TIMEOUT = 2.


def follow(port, target, guard, stop, report):
    pending = None
    deadline = 0.
    blocked = 0
    try:
        while not stop.is_set():
            state = gripper.read(port)
            guard()
            if not state.ready:
                raise RuntimeError(f"夹爪未就绪或故障 0x{state.fault:02x}")
            report(state)
            contact = (state.status >> 6) & 3
            if state.status & 8 and contact in (1, 2):
                blocked = -1 if contact == 1 else 1
                pending = None
            elif pending is not None:
                if not state.moving and abs(state.position - pending) <= DEADBAND:
                    pending = None
                elif monotonic() >= deadline:
                    raise TimeoutError("夹爪小步运动未确认到位")
            elif state.moving:
                raise RuntimeError("检测到未请求的夹爪运动")
            opening = target()
            if opening is not None and (type(opening) not in (int, float)
                                        or not math.isfinite(opening) or not 0 <= opening <= 40):
                raise ValueError("夹爪目标开度必须在 0 至 40 mm")
            if stop.is_set():
                break
            if opening is None:
                if pending is not None:
                    guard()
                    gripper.write(port, 1)
                    pending = None
            elif pending is None:
                desired = round(255 * (1 - opening / 40))
                difference = desired - state.position
                if abs(difference) > DEADBAND:
                    direction = 1 if difference > 0 else -1
                    if direction != blocked:
                        command = state.position + direction * min(STEP, abs(difference))
                        guard()
                        if stop.is_set():
                            break
                        # Set before write so a lost reply still triggers a stop attempt.
                        pending = command
                        deadline = monotonic() + TIMEOUT
                        force = gripper.CLOSE_FORCE if direction > 0 else gripper.OPEN_FORCE
                        gripper.write(port, 9, command << 8, gripper.motion_word(force))
                        blocked = 0
            stop.wait(PERIOD)
    finally:
        if pending is not None:
            # Re-enabling an unready gripper can initiate homing.
            state = gripper.read(port)
            if not state.ready:
                raise RuntimeError("无法确认夹爪已使能，未发送停止命令")
            gripper.write(port, 1)
