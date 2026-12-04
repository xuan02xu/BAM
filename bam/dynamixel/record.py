# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import json
import datetime
import os
import numpy as np
import argparse
import time
from .dynamixel import DynamixelActuatorV1, DynamixelXL320
from bam.trajectory import *

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--mass", type=float, required=True)
arg_parser.add_argument("--arm-mass", type=float, required=True)
arg_parser.add_argument("--length", type=float, required=True)
arg_parser.add_argument("--port", type=str, default="/dev/ttyUSB0")
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--trajectory", type=str, default="lift_and_drop")
arg_parser.add_argument("--motor", type=str, required=True)
arg_parser.add_argument("--kp", type=int, default=32)
arg_parser.add_argument("--vin", type=float, default=15.0)
args = arg_parser.parse_args()

if args.trajectory not in trajectories:
    raise ValueError(f"Unknown trajectory: {args.trajectory}")

_XL330_MOTORS = {"xl330", "xl330i"}

# XL330-specific conversion helpers
_XL330_RADS_PER_SEC_PER_COUNT = 0.229 * (2.0 * np.pi / 60.0)
_XL330_PWM_LIMIT = 885  # XL330 Present PWM limit (counts)


def convert_xl330_velocity(raw_signed: float) -> float:
    return float(raw_signed) * _XL330_RADS_PER_SEC_PER_COUNT


def convert_xl330_pwm_to_duty(raw: float) -> float:
    x = float(raw)
    if x > 2**15 - 1:
        x -= 2**16
    return np.clip(x / _XL330_PWM_LIMIT, -1.0, 1.0)


# XH540-W270 support ──────────────────────────────────────────────────────────
# rustypot's Xl430PyController has the X-series (protocol 2) control table used
# by the XH540-W270, but it reads/writes raw counts (no rad conversion, unsigned
# decoding), whereas Xl330PyController works in radians. This adapter exposes
# the same interface as Xl330PyController so the XL330 code paths can be reused.
_XH540_MOTORS = {"xh540_w270"}
_XH540_BAUDRATE = 4000000  # Must match the servo's Baud Rate register
_XH540_POSITION_MODE = 3


def _to_signed(raw: int, bits: int) -> int:
    raw = int(raw)
    return raw - (1 << bits) if raw >= (1 << (bits - 1)) else raw


def rad_to_dxl_pos(rad: float) -> int:
    # Same convention as rustypot's XL330: raw 2048 <-> 0 rad
    return int(4096.0 * (np.pi + rad) / (2.0 * np.pi))


def dxl_pos_to_rad(raw: int) -> float:
    return 2.0 * np.pi * _to_signed(raw, 32) / 4096.0 - np.pi


class XH540Controller:
    def __init__(self, port: str, baudrate: int, timeout: float):
        from rustypot import Xl430PyController

        self.c = Xl430PyController(port, baudrate=baudrate, timeout=timeout)

    def check_ready(self, id: int):
        mode = self.c.read_operating_mode(id)[0]
        if mode != _XH540_POSITION_MODE:
            raise RuntimeError(
                f"Operating mode is {mode}, expected {_XH540_POSITION_MODE} (position)"
            )
        pwm_limit = self.c.read_pwm_limit(id)[0]
        if pwm_limit != _XL330_PWM_LIMIT:
            raise RuntimeError(
                f"PWM limit is {pwm_limit}, expected {_XL330_PWM_LIMIT} (duty conversion assumes it)"
            )

    def write_goal_position(self, id: int, rad: float):
        self.c.write_goal_position(id, rad_to_dxl_pos(rad))

    def read_present_position(self, id: int):
        return [dxl_pos_to_rad(self.c.read_present_position(id)[0])]

    def read_present_velocity(self, id: int):
        return [_to_signed(self.c.read_present_velocity(id)[0], 32)]

    def read_present_pwm(self, id: int):
        return [_to_signed(self.c.read_present_pwm(id)[0], 16)]

    def __getattr__(self, name):
        # write_torque_enable, write_position_p_gain, read_present_input_voltage, ...
        return getattr(self.c, name)


_X_SERIES_MOTORS = _XL330_MOTORS | _XH540_MOTORS
trajectory = trajectories[args.trajectory]

# ── Controller initialisation ────────────────────────────────────────────────
if args.motor in _X_SERIES_MOTORS:
    if args.motor in _XH540_MOTORS:
        c = XH540Controller(args.port, baudrate=_XH540_BAUDRATE, timeout=0.01)
        ID = 1
        c.check_ready(ID)
    else:
        from rustypot import Xl330PyController

        c = Xl330PyController(args.port, baudrate=1000000, timeout=0.01)
        ID = 1

    # Move to the trajectory start, set the P gain (shared by XL330 / XH540)
    start = time.time()
    while time.time() - start < 1.0:
        goal_position, torque_enable = trajectory(0)
        if torque_enable:
            c.write_goal_position(ID, goal_position)
        c.write_torque_enable(ID, torque_enable)
        c.write_position_p_gain(ID, args.kp)
else:
    dxl = DynamixelActuatorV1(args.port)

    start = time.time()
    while time.time() - start < 1.0:
        goal_position, torque_enable = trajectory(0)
        if torque_enable:
            dxl.set_goal_position(goal_position)
        dxl.set_torque(torque_enable)
        dxl.set_p_gain(args.kp)

# ── Recording loop ───────────────────────────────────────────────────────────
start = time.time()
data = {
    "mass": args.mass,
    "arm-mass": args.arm_mass,
    "length": args.length,
    "kp": args.kp,
    "vin": args.vin,
    "motor": args.motor,
    "trajectory": args.trajectory,
    "entries": [],
}

while time.time() - start < trajectory.duration:
    t = time.time() - start
    goal_position, new_torque_enable = trajectory(t)
    if new_torque_enable != torque_enable:
        if args.motor in _X_SERIES_MOTORS:
            c.write_torque_enable(ID, new_torque_enable)
        else:
            dxl.set_torque(new_torque_enable)
        torque_enable = new_torque_enable
        time.sleep(0.001)
    if torque_enable:
        if args.motor in _X_SERIES_MOTORS:
            c.write_goal_position(ID, goal_position)
        else:
            dxl.set_goal_position(goal_position)
        time.sleep(0.001)

    t0 = time.time() - start

    if args.motor in _X_SERIES_MOTORS:
        entry = {}
        entry["position"] = c.read_present_position(ID)[0]
        entry["speed"] = convert_xl330_velocity(c.read_present_velocity(ID)[0])
        entry["load"] = convert_xl330_pwm_to_duty(c.read_present_pwm(ID)[0])
        entry["input_volts"] = c.read_present_input_voltage(ID)[0] / 10.0
        entry["temp"] = c.read_present_temperature(ID)[0]
    else:
        entry = dxl.read_data()

    t1 = time.time() - start

    entry["timestamp"] = (t0 + t1) / 2.0
    entry["goal_position"] = goal_position
    entry["torque_enable"] = torque_enable
    data["entries"].append(entry)

# ── Return to zero ───────────────────────────────────────────────────────────
goal_position = data["entries"][-1]["position"]
return_dt = 0.01
max_variation = return_dt * 1.0
while abs(goal_position) > 0:
    if goal_position > 0:
        goal_position = max(0, goal_position - max_variation)
    else:
        goal_position = min(0, goal_position + max_variation)
    if args.motor in _X_SERIES_MOTORS:
        c.write_goal_position(ID, goal_position)
    else:
        dxl.set_goal_position(goal_position)
    time.sleep(return_dt)

if args.motor in _X_SERIES_MOTORS:
    c.write_torque_enable(ID, False)
else:
    dxl.set_torque(False)

# ── Save ─────────────────────────────────────────────────────────────────────
date = datetime.datetime.now().strftime("%Y-%m-%d_%Hh%Mm%S")
filename = f"{args.logdir}/{date}.json"
json.dump(data, open(filename, "w"))
