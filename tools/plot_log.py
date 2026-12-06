#!/usr/bin/env python3
"""Plot drone-fc binary logs (simulator or board).

    python tools/plot_log.py build/pc/logs/*.bin            # writes <log>.png next to each log
    python tools/plot_log.py hover.bin --show               # also open a window
    python tools/plot_log.py hover.bin --t0 7 --t1 10       # time window (s)

Layout mirrors core/include/fc/log_record.hpp (kLogVersion 1). For simulator logs ("sim:" in
the header) debug[0..7] hold truth: roll, pitch, yaw (rad), altitude (m, up), vel_down (m/s),
body rates p, q, r (rad/s).

Needs numpy and matplotlib (conda env 'drone-fc').
"""
import argparse
import os
import sys

import numpy as np

LOG_MAGIC = 0x4C434644
LOG_VERSION = 1

HEADER = np.dtype([
    ("magic", "<u4"), ("version", "<u2"), ("record_size", "<u2"), ("rate_hz", "<u4"),
    ("reserved", "<u4"), ("source", "S16"),
])
RECORD = np.dtype([
    ("t_us", "<u4"), ("status", "<u2"), ("failsafe", "<u2"),
    ("gyro_raw", "<f4", 3), ("gyro_filt", "<f4", 3), ("accel", "<f4", 3), ("q", "<f4", 4),
    ("rate_sp", "<f4", 3), ("pid_out", "<f4", 3), ("throttle", "<f4"), ("motor", "<f4", 4),
    ("motor_hz", "<f4", 4), ("battery_v", "<f4"), ("step_us", "<f4"), ("debug", "<f4", 8),
])
assert HEADER.itemsize == 32 and RECORD.itemsize == 160

ARMED, ANGLE_MODE = 1, 2
FS_NAMES = {0x01: "RC loss", 0x02: "batt warn", 0x04: "batt crit", 0x08: "gyro fault",
            0x10: "loop overrun", 0x20: "motor fault"}


def load(path):
    raw = np.fromfile(path, dtype=np.uint8)
    hdr = raw[:HEADER.itemsize].view(HEADER)[0]
    if hdr["magic"] != LOG_MAGIC:
        raise ValueError(f"{path}: not a drone-fc log (bad magic)")
    if hdr["version"] != LOG_VERSION or hdr["record_size"] != RECORD.itemsize:
        raise ValueError(f"{path}: log version {hdr['version']} / record {hdr['record_size']} B, "
                         f"this script reads v{LOG_VERSION} / {RECORD.itemsize} B")
    body = raw[HEADER.itemsize:]
    n = body.size // RECORD.itemsize
    rec = body[: n * RECORD.itemsize].view(RECORD)
    return hdr, rec


def quat_to_euler(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.stack([roll, pitch, yaw], axis=1)


def shade_armed(ax, t, armed):
    edges = np.flatnonzero(np.diff(armed.astype(int))) + 1
    starts = ([0] if armed[0] else []) + [i for i in edges if armed[i]]
    ends = [i for i in edges if not armed[i]] + ([len(t) - 1] if armed[-1] else [])
    for s, e in zip(starts, ends):
        ax.axvspan(t[s], t[e], color="0.92", zorder=0)


def mark_events(ax, t, rec):
    fs = rec["failsafe"]
    prev = 0
    for i in np.flatnonzero(np.diff(fs.astype(int)) != 0) + 1:
        new = int(fs[i]) & ~prev
        prev = int(fs[i])
        for bit, name in FS_NAMES.items():
            if new & bit and t[i] > 0.1:  # skip the boot-time 'no RC yet' flag
                ax.axvline(t[i], color="#c0392b", lw=0.8, ls="--")
                ax.text(t[i], ax.get_ylim()[1], " " + name, color="#c0392b", fontsize=7, va="top")
    armed = (rec["status"] & ARMED) != 0
    for i in np.flatnonzero(np.diff(armed.astype(int)) == -1) + 1:
        ax.axvline(t[i], color="k", lw=0.8)
        ax.text(t[i], ax.get_ylim()[0], " disarm", fontsize=7, va="bottom")


def psd(x, fs):
    x = x - x.mean()
    n = 1024
    if len(x) < n:
        return None, None
    segs = len(x) // n
    win = np.hanning(n)
    p = np.zeros(n // 2 + 1)
    for k in range(segs):
        p += np.abs(np.fft.rfft(x[k * n:(k + 1) * n] * win)) ** 2
    return np.fft.rfftfreq(n, 1 / fs), p / segs


def plot(path, t0=None, t1=None, show=False):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    hdr, rec = load(path)
    src = hdr["source"].split(b"\0")[0].decode(errors="replace")
    is_sim = src.startswith("sim")
    t = rec["t_us"] * 1e-6
    sel = np.ones(len(t), bool)
    if t0 is not None:
        sel &= t >= t0
    if t1 is not None:
        sel &= t <= t1
    rec, t = rec[sel], t[sel]
    armed = (rec["status"] & ARMED) != 0
    deg = np.degrees
    est = deg(quat_to_euler(rec["q"]))
    dbg = rec["debug"]

    fig, axes = plt.subplots(6, 1, figsize=(12, 15), sharex=False,
                             gridspec_kw={"height_ratios": [1, 1, 1, 1, 0.8, 1]})
    fig.suptitle(f"{os.path.basename(path)}  ({src}, {hdr['rate_hz']} Hz, {len(t)} records)", fontsize=11)
    colors = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd"]

    ax = axes[0]
    for i, name in enumerate(["roll", "pitch"]):
        ax.plot(t, est[:, i], color=colors[i], lw=1.0, label=f"{name} estimate")
        if is_sim:
            ax.plot(t, deg(dbg[:, i]), color=colors[i], lw=0.8, ls=":", label=f"{name} truth")
    ax.set_ylabel("attitude (deg)")
    ax.legend(loc="upper right", fontsize=7, ncol=4)

    ax = axes[1]
    for i, name in enumerate(["roll", "pitch", "yaw"]):
        ax.plot(t, deg(rec["rate_sp"][:, i]), color=colors[i], lw=0.8, ls="--", label=f"{name} setpoint")
        ax.plot(t, deg(rec["gyro_filt"][:, i]), color=colors[i], lw=0.9, label=f"{name} gyro (filtered)")
    ax.set_ylabel("body rate (deg/s)")
    ax.legend(loc="upper right", fontsize=7, ncol=3)

    ax = axes[2]
    for i in range(4):
        ax.plot(t, rec["motor"][:, i], color=colors[i], lw=0.8, label=f"M{i}")
    ax.plot(t, rec["throttle"], color="k", lw=0.8, ls=":", label="throttle")
    ax.set_ylabel("motor cmd (0..1)")
    ax.set_ylim(-0.05, 1.05)
    ax.legend(loc="upper right", fontsize=7, ncol=5)

    ax = axes[3]
    if is_sim:
        ax.plot(t, dbg[:, 3], color="k", lw=1.0, label="altitude (truth)")
        ax.set_ylabel("altitude (m)")
        ax2 = ax.twinx()
        ax2.plot(t, rec["battery_v"], color="#e67e22", lw=0.8, label="battery V (filtered)")
        ax2.set_ylabel("battery (V)", color="#e67e22")
    else:
        ax.plot(t, rec["battery_v"], color="#e67e22", lw=0.8)
        ax.set_ylabel("battery (V)")
    ax.legend(loc="upper left", fontsize=7)

    ax = axes[4]
    ax.plot(t, rec["step_us"], color="0.3", lw=0.6)
    ax.set_ylabel("step time (us)")
    ax.set_yscale("log")

    for ax in axes[:5]:
        ax.grid(alpha=0.3)
        shade_armed(ax, t, armed)
    for ax in axes[:3]:
        mark_events(ax, t, rec)
    axes[4].set_xlabel("time (s)  (grey = armed)")

    ax = axes[5]
    fs = float(hdr["rate_hz"])
    a = armed & (rec["throttle"] > 0.1)
    if a.sum() > 4096:
        f, p_raw = psd(rec["gyro_raw"][a, 0], fs)
        _, p_flt = psd(rec["gyro_filt"][a, 0], fs)
        ax.semilogy(f, p_raw, lw=0.8, label="roll gyro raw")
        ax.semilogy(f, p_flt, lw=0.8, label="roll gyro after RPM notch + LPF")
        mh = rec["motor_hz"][a].mean(axis=0)
        for i, h in enumerate(mh):
            ax.axvline(h, color=colors[i], lw=0.6, ls=":")
        ax.set_xlabel("frequency (Hz)  (dotted: mean motor rotation frequency)")
        ax.set_ylabel("gyro PSD (arb.)")
        ax.legend(fontsize=7)
        ax.grid(alpha=0.3, which="both")
    else:
        ax.text(0.5, 0.5, "not enough armed flight for a spectrum", ha="center", transform=ax.transAxes)
        ax.set_axis_off()

    fig.tight_layout(rect=(0, 0, 1, 0.98))
    out = os.path.splitext(path)[0] + ".png"
    fig.savefig(out, dpi=110)
    print(f"wrote {out}")
    if show:
        plt.show()
    plt.close(fig)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--t0", type=float)
    ap.add_argument("--t1", type=float)
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args(argv)
    for p in a.logs:
        plot(p, a.t0, a.t1, a.show)
    return 0


if __name__ == "__main__":
    sys.exit(main())
