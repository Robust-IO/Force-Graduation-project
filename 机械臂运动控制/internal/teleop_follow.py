"""SO-101 Cartesian tracking in mm and degrees. No device or wall-clock access."""
from collections import deque
import math

from internal.servo_control import PERIOD, braking_speed, clamp_length

FILTER_TIME = .06
POSITION_TAU = .020
REVERSE_MM = .25
IMMEDIATE_REVERSE_MM = .50
FEEDFORWARD_TTL = .03
FEEDFORWARD = .75
CATCH_UP = .30  # maximum request time after the last advance of each coordinate
CATCH_MM = 2.5
CATCH_DEG = .5
MAX_MISMATCH_MM = 40.
MAX_MISMATCH_DEG = 45.


class Follower:
    """Keep one absolute ideal pose. History is for differentiation, never a command queue."""
    def __init__(self, stamp, pose, gear):
        self.gear = gear
        self.stamp = stamp
        self.target = pose
        self.raw = pose
        self.retreat = [0] * 3
        self.history = deque([(stamp, pose)], maxlen=8)
        self.filtered = (0.,) * 4
        self.frontier = list(pose)
        self.return_edge = list(pose)
        self.return_until = [stamp] * 4
        self.direction = [0] * 4
        self.until = [stamp] * 4
        self.held = ""
        self.last_command = pose
        self.remaining = [CATCH_MM, CATCH_DEG]
        self.requested = (0., 0.)
        self.available = (0., 0.)

    def _consume(self, command):
        # Count the acknowledged path, not time at the requested speed.
        self.remaining[0] = max(0., self.remaining[0] - math.dist(command[:3], self.last_command[:3]))
        self.remaining[1] = max(0., self.remaining[1] - abs(command[3]-self.last_command[3]))
        self.last_command = command

    def _reversing(self, i, advance, sign, trend):
        if advance > -REVERSE_MM:
            self.retreat[i] = 0
            return False
        self.retreat[i] = min(2, self.retreat[i] + 1)
        return (advance <= -IMMEDIATE_REVERSE_MM or
                (self.retreat[i] >= 2 and (sign*trend < 0 or sign*self.filtered[i] < 0)))

    def update(self, stamp, target, command):
        if stamp <= self.stamp or not all(map(math.isfinite, (stamp, *target, *command))):
            raise ValueError("跟随时间或位姿无效")
        self._consume(command)
        while len(self.history) > 1 and self.history[1][0] <= stamp - FILTER_TIME:
            self.history.popleft()
        then, old = self.history[0]
        dt = max(stamp - then, FILTER_TIME)
        self.filtered = tuple((x-y)/dt for x,y in zip(target, old, strict=True))
        self.history.append((stamp, target))
        alpha = -math.expm1(-(stamp-self.stamp) / POSITION_TAU)
        smoothed = list(target)
        for i, (goal, current) in enumerate(zip(target, command, strict=True)):
            dead = self.gear.dead_deg if i == 3 else self.gear.dead_mm
            error = goal - current
            sign = 1 if error > 0 else -1
            advance = sign*(goal - self.frontier[i])
            if i < 3:
                smoothed[i] = self.target[i] + alpha*(goal-self.target[i])
                # Never let the filter keep requesting the old side after a crossing.
                if error*(smoothed[i]-current) <= 0 or abs(error) <= dead:
                    smoothed[i] = goal
                if abs(error) <= dead:
                    self.retreat[i] = 0
                    reversing = False
                else:
                    reversing = self._reversing(i, advance, sign, smoothed[i]-self.target[i])
            else:
                reversing = advance < -dead
            # A small encoder twitch must not restart a large, expired correction.
            threshold = 4*dead if stamp >= self.until[i] and self.direction[i] == sign else dead
            if abs(error) <= dead:
                self.direction[i] = 0
                self.frontier[i] = self.return_edge[i] = current
                self.until[i] = self.return_until[i] = stamp
            elif advance > threshold and sign*(goal - self.raw[i]) > 0:
                # Other axes and repeated jitter at the same position cannot renew pursuit.
                self.direction[i] = sign
                self.frontier[i] = self.return_edge[i] = goal
                self.until[i] = stamp + CATCH_UP
                self.return_until[i] = stamp
                self.remaining[int(i == 3)] = CATCH_DEG if i == 3 else CATCH_MM
            elif reversing:
                self.until[i] = stamp
                # Do not rectify repeated back-and-forth jitter into unidirectional travel.
                if sign*(goal - self.return_edge[i]) < -dead:
                    self.return_edge[i] = goal
                    self.return_until[i] = stamp + FEEDFORWARD_TTL
                    self.remaining[int(i == 3)] = CATCH_DEG if i == 3 else CATCH_MM
                elif sign*(goal - self.return_edge[i]) > dead:
                    self.return_until[i] = stamp
        self.stamp, self.raw, self.target = stamp, target, tuple(smoothed)

    def request(self, now, command):
        gear = self.gear
        self._consume(command)
        held = []
        rates = []
        for i, (goal, current, ff) in enumerate(zip(self.target, command, self.filtered, strict=True)):
            error = goal - current
            dead = gear.dead_deg if i == 3 else gear.dead_mm
            if i < 3:
                # A newly acknowledged step may already have reached the raw target.
                raw_error = self.raw[i] - current
                error = math.copysign(min(abs(error), abs(raw_error)), error) if error*raw_error > 0 else 0.
            if now - self.stamp >= FEEDFORWARD_TTL:
                ff = 0.
            rate = 0.
            if abs(error) > dead:
                if now >= self.until[i] or self.direction[i] * error <= 0:
                    # During a sustained reversal, honor only fresh hand motion, never old position debt.
                    speed = (min(gear.yaw_speed, gear.limits.yaw_speed) if i == 3
                             else min(gear.speed, gear.limits.speed))
                    if (now < self.return_until[i] and abs(error) > speed*CATCH_UP
                            and ff*error < 0 and abs(ff)*FILTER_TIME > 3*dead):
                        rate = FEEDFORWARD*ff
                    else:
                        held.append(("X", "Y", "Z", "Rz")[i])
                else:
                    gain = gear.yaw_gain if i == 3 else gear.xyz_gain
                    decel = gear.limits.yaw_decel if i == 3 else gear.limits.decel
                    rate = gain*error + (FEEDFORWARD*ff if ff*error > 0 else 0.)
                    braking = math.sqrt(2*decel*abs(error))
                    rate = math.copysign(min(abs(rate), braking, abs(error)/PERIOD), error)
            rates.append(rate)
        requested = clamp_length(tuple(rates[:3]), gear.speed)
        rotation = max(-gear.yaw_speed, min(gear.yaw_speed, rates[3]))
        self.requested = math.hypot(*requested), abs(rotation)
        speed = min(gear.speed, gear.limits.speed, braking_speed(self.remaining[0], gear.limits.decel))
        yaw_speed = min(gear.yaw_speed, gear.limits.yaw_speed, braking_speed(self.remaining[1], gear.limits.yaw_decel))
        self.available = speed, yaw_speed
        if speed == 0. and any(rates[:3]):
            held.append("XYZ")
        if yaw_speed == 0. and rates[3]:
            held.append("Rz")
        self.held = "/".join(held)
        return clamp_length(requested, speed), max(-yaw_speed, min(yaw_speed, rotation))
