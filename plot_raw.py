"""
Plot raw BAM recordings (no processing needed) and check error_gain.

Run from the BAM repo root:  python3 plot_raw.py
"""
import glob
import json
import os

import numpy as np
import matplotlib.pyplot as plt

# ── Settings ────────────────────────────────────────────────────────────────
DATA_DIRS = ["data_raw", "data_test"]  # every *.json in these folders is plotted
OUT_DIR = "plots"                      # PNGs are saved here
SHOW = True                            # also open a window for each log
PWM_LIMIT = 885
KP_DIVISOR = 128                       # value currently in XH540W270Actuator
ERROR_GAIN = (4096 / (2 * np.pi)) / (KP_DIVISOR * PWM_LIMIT)
SATURATION = 0.95                      # ignore samples with |duty| above this
MIN_ERROR = 0.01                       # [rad] ignore tiny errors (encoder quantisation)
# ────────────────────────────────────────────────────────────────────────────


def load(path):
    d = json.load(open(path))
    E = d["entries"]
    col = lambda k: np.array([e[k] for e in E], dtype=float)
    return d, {
        "t": col("timestamp"),
        "q": col("position"),
        "goal": col("goal_position"),
        "speed": col("speed"),
        "duty": col("load"),
        "volts": col("input_volts"),
        "torque": np.array([bool(e["torque_enable"]) for e in E]),
    }


def estimate_error_gain(d, s):
    """Least-squares fit of measured duty = g * kp * (goal - q)."""
    x = d["kp"] * (s["goal"] - s["q"])
    ok = s["torque"] & (np.abs(s["duty"]) < SATURATION) & (np.abs(s["goal"] - s["q"]) > MIN_ERROR)
    if ok.sum() < 10:
        return None, int(ok.sum())
    g = float(np.dot(x[ok], s["duty"][ok]) / np.dot(x[ok], x[ok]))
    return g, int(ok.sum())


def plot(path, d, s, g_fit):
    name = os.path.basename(path)
    pred = np.clip(ERROR_GAIN * d["kp"] * (s["goal"] - s["q"]), -1, 1)
    pred[~s["torque"]] = 0.0

    fig, (a1, a2, a3) = plt.subplots(3, sharex=True, figsize=(10, 8))
    fig.suptitle(
        f"{name}  |  {d['trajectory']}  m={d['mass']} kg  arm={d.get('arm-mass', d.get('arm_mass'))} kg  "
        f"l={d['length']} m  kp={d['kp']}  vin(log)={d['vin']}  V(meas)={s['volts'].mean():.2f}"
    )
    a1.plot(s["t"], s["goal"], "k--", label="goal")
    a1.plot(s["t"], s["q"], label="measured q")
    a1.set_ylabel("angle [rad]")

    a2.plot(s["t"], s["speed"], label="measured speed")
    a2.set_ylabel("speed [rad/s]")

    a3.plot(s["t"], s["duty"], label="measured duty (load)")
    a3.plot(s["t"], pred, alpha=0.7, label=f"predicted duty, divisor {KP_DIVISOR}")
    title = "duty"
    if g_fit is not None:
        title += f"   fitted error_gain={g_fit:.5f}  (div 128 -> {ERROR_GAIN * KP_DIVISOR / 128:.5f}, div 256 -> {ERROR_GAIN * KP_DIVISOR / 256:.5f})"
    a3.set_title(title, fontsize=9)
    a3.set_ylabel("duty [-1, 1]")
    a3.set_xlabel("time [s]")

    for ax in (a1, a2, a3):
        ax.fill_between(s["t"], 0, 1, where=~s["torque"], color="red", alpha=0.15,
                        transform=ax.get_xaxis_transform(), label="torque off")
        ax.grid()
        ax.legend(loc="upper right", fontsize=8)

    fig.tight_layout()
    os.makedirs(OUT_DIR, exist_ok=True)
    out = os.path.join(OUT_DIR, name.replace(".json", ".png"))
    fig.savefig(out, dpi=110)
    return out


def main():
    files = sorted(f for d in DATA_DIRS for f in glob.glob(os.path.join(d, "*.json")))
    if not files:
        print("No .json found in", DATA_DIRS)
        return
    for path in files:
        d, s = load(path)
        dt = np.diff(s["t"])
        g_fit, n_used = estimate_error_gain(d, s)
        g_txt = f"{g_fit:.5f} (from {n_used} samples)" if g_fit else f"n/a ({n_used} samples)"
        print(
            f"{path}: n={len(s['t'])}  rate={1 / dt.mean():.0f} Hz (max gap {dt.max() * 1000:.0f} ms)  "
            f"V={s['volts'].min():.1f}-{s['volts'].max():.1f}  error_gain={g_txt}"
        )
        print("   ->", plot(path, d, s, g_fit))
    print(f"\nReference error_gain: divisor 128 = {(4096 / (2 * np.pi)) / (128 * PWM_LIMIT):.5f}, "
          f"divisor 256 = {(4096 / (2 * np.pi)) / (256 * PWM_LIMIT):.5f}")
    if SHOW:
        plt.show()


if __name__ == "__main__":
    main()
