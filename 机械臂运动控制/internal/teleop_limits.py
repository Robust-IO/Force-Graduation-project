"""SO-101 only. All coordinates refer to the FR5 base and tool 0 flange in mm."""
from dataclasses import dataclass
import math

from internal.fr5_prediction import joint_scale, joints
from internal.servo_control import PERIOD, ZERO, braking_speed, ramp, yaw_ramp
from internal.servo_joint import MAX_JOINT_STEP, numbers, wrap
from internal.teleop_mapping import SO101_LIMITS

EDGE_MM = 5.  # Inset for command generation. Not a measured physical stop distance.
WORKSPACE_BRAKE = "工作空间制动"
PREDICT_STEP = .9 * MAX_JOINT_STEP


@dataclass(frozen=True)
class Workspace:
    low: tuple
    high: tuple

    def __post_init__(self):
        for a, b in zip(numbers(self.low, 3), numbers(self.high, 3)):
            if b - a <= 2 * EDGE_MM:
                raise ValueError(f"工作空间各轴上下界应递增，宽度须大于 {2*EDGE_MM:g} mm")

    def contains(self, xyz):
        return len(xyz) == 3 and all(a <= x <= b for x, a, b in zip(xyz, self.low, self.high))

    def check(self, xyz):
        if not self.contains(xyz):
            raise ValueError(f"工具 0 法兰超出工作空间 · XYZ {xyz} mm · 下界 {self.low}，上界 {self.high}")

    def check_start(self, pose, actual):
        self.check(pose[:3])
        predicted = joints(pose[:3], pose[5])
        if any(abs(wrap(a-b)) > 1. for a, b in zip(numbers(actual, 6), predicted)):
            raise ValueError("实测关节构型与竖直向下预测模型不符，拒绝接合")


# Fixed in the base frame: repeatedly releasing F cannot move the envelope.
DEFAULT_WORKSPACE = Workspace((-510., -264., 295.), (-310., -24., 480.))
TRIAL_WORKSPACE = Workspace(DEFAULT_WORKSPACE.low, (-310., -24., 540.))


def workspace_from_args(bounds, stage="baseline"):
    if bounds is None:
        return TRIAL_WORKSPACE if stage in ("trial", "tracking", "adaptive") else DEFAULT_WORKSPACE
    return Workspace(tuple(bounds[::2]), tuple(bounds[1::2]))


def limit_step(xyz, rz, step, workspace, previous, limits=SO101_LIMITS):
    """Predict the next tick and its braking path before the controller's IK/FK checks."""
    workspace.check(xyz)
    step = numbers(step, 4)
    previous = numbers(previous, 4)
    length = math.hypot(*step[:3])
    reason = ""
    if length:
        room = min(((high-x if dx > 0 else x-low) - EDGE_MM)*length/abs(dx)
                   for x, dx, low, high in zip(xyz, step, workspace.low, workspace.high) if dx)
        if braking_speed(room, limits.decel) * PERIOD < length:
            # Reject the proposed direction. Brake the last confirmed motion instead of
            # scaling an unrelated tangential component abruptly to zero at a corner.
            v = ramp(tuple(x/PERIOD for x in previous[:3]), ZERO, limits)
            w = yaw_ramp(previous[3]/PERIOD, 0., limits)
            step = tuple(x*PERIOD for x in (*v,w))
            reason = WORKSPACE_BRAKE
    scale = joint_scale(xyz, rz, step, PREDICT_STEP)
    if scale < 1.:
        step = tuple(v*scale for v in step)
        reason = reason or "关节限速"
    if (math.dist(previous[:3], step[:3]) > limits.decel*PERIOD**2 + 1e-10
            or abs(previous[3]-step[3]) > limits.yaw_decel*PERIOD**2 + 1e-10):
        raise ValueError("限幅后指令速度突变，停止跟随")
    workspace.check(tuple(x+d for x,d in zip(xyz, step)))
    return step, reason
