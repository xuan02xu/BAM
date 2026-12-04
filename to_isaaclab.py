"""Convert a BAM params file into Isaac Lab DCMotorCfg values.

Usage: edit the settings below, then run `python3 to_isaaclab.py`.

BAM voltage-controlled model (bam/actuator.py):
    tau = kt/R * clip(error_gain*Kp*e, ±max_pwm) * vin - kt^2/R * w - friction
Isaac Lab DCMotorCfg:
    tau = clip(stiffness*e - damping*w,
               sat*(-1 - w/w_max), sat*(1 - w/w_max))
These are identical (friction aside) with
    stiffness = error_gain*Kp*vin*max_pwm*kt/R
    damping   = kt^2/R
    sat       = vin*max_pwm*kt/R
    w_max     = vin*max_pwm/kt
Only the Coulomb + viscous friction of a model can be expressed this way:
load-dependent / Stribeck terms (m2..m6) are dropped, which is why m1 is the
model meant for this export.
"""

import json

from bam.actuator import VoltageControlledActuator
from bam.model import load_model

# ── Settings ────────────────────────────────────────────────────────────────
PARAMS = "params/xh540_w270/m1.json"  # BAM fit output (m1 recommended)
KP = 800  # Dynamixel Position P Gain used on the robot
VIN = 16.5  # Supply voltage on the robot [V]
JOINT_NAMES_EXPR = [".*"]  # Joints driven by this motor
VISCOUS_INTO_DAMPING = True  # Fold BAM viscous friction into damping
# ────────────────────────────────────────────────────────────────────────────


def main():
    model = load_model(PARAMS)
    actuator = model.actuator
    if not isinstance(actuator, VoltageControlledActuator):
        raise NotImplementedError(
            f"{type(actuator).__name__}: only voltage-controlled actuators are supported"
        )

    kt = model.kt.value
    R = model.R.value
    max_pwm = actuator.max_pwm
    back_emf = kt**2 / R
    viscous = model.friction_viscous.value

    values = {
        "stiffness": actuator.error_gain * KP * VIN * max_pwm * kt / R,
        "damping": back_emf + (viscous if VISCOUS_INTO_DAMPING else 0.0),
        "saturation_effort": VIN * max_pwm * kt / R,
        "effort_limit": VIN * max_pwm * kt / R,
        "velocity_limit": VIN * max_pwm / kt,
        "armature": model.armature.value,
        "friction": model.friction_base.value,
    }

    print(f"# From {PARAMS} (model {model.name}, actuator {model.actuator_name})")
    print(f"# Kp={KP}, vin={VIN} V, kt={kt:.4f}, R={R:.4f}")
    print(f"# back-EMF damping={back_emf:.4f}, viscous friction={viscous:.4f}")
    print(f"# command_delay={model.command_delay.value * 1000:.2f} ms (not modelled)")
    if model.name != "m1":
        print(
            f"# WARNING: {model.name} has load-dependent/Stribeck friction that "
            "DCMotorCfg cannot represent; only its base friction is exported."
        )
    print("# NOTE: 'friction' is BAM's Coulomb torque [Nm]; check how your Isaac Lab")
    print("#       version passes it to PhysX before relying on it.")
    print()
    print("from isaaclab.actuators import DCMotorCfg")
    print()
    print("MOTOR_CFG = DCMotorCfg(")
    print(f"    joint_names_expr={json.dumps(JOINT_NAMES_EXPR)},")
    for key, value in values.items():
        print(f"    {key}={value:.6g},")
    print(")")


if __name__ == "__main__":
    main()
