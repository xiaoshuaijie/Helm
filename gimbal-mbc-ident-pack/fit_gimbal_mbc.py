#!/usr/bin/env python3
"""
云台刚体动力学分步离线辨识脚本（适配 GimbalMbc.hpp，标准 FLU 右手系）。

CSV 表头要求（顺序任意，列名匹配即可）：
    t_us,active,pit,yaw,gyro_pit,gyro_yaw,u_pit,u_yaw
单位：
    t_us: 微秒, active: 0/1, pit/yaw: rad, gyro_pit/gyro_yaw: rad/s, u_pit/u_yaw: N*m

注意：
    若单份 CSV 内包含多次激励且中间存在停顿（active == 0），本脚本会按
    active > 0.5 的连续段分别进行零相位低通滤波（filtfilt）与梯度求导，
    不会跨段微分导致尖峰。
"""

import argparse
import numpy as np
from scipy.signal import butter, filtfilt


def _contiguous_runs(mask: np.ndarray, min_len: int = 30):
    idx = np.flatnonzero(mask)
    if len(idx) == 0:
        return []
    breaks = np.where(np.diff(idx) > 1)[0] + 1
    groups = np.split(idx, breaks)
    return [g for g in groups if len(g) >= min_len]


def load_segments(path: str, fs_cutoff_hz: float, trim_sec: float = 0.1):
    d = np.genfromtxt(path, delimiter=",", names=True)
    if d.size == 0:
        raise ValueError(f"Empty CSV: {path}")

    runs = _contiguous_runs(d["active"] > 0.5, min_len=40)
    if not runs:
        raise ValueError(f"No contiguous active > 0.5 segments (>=40 samples) in {path}")

    cols = {k: [] for k in ("pit", "w_pit", "a_pit", "u_pit", "w_yaw", "a_yaw", "u_yaw")}
    for g in runs:
        t = (d["t_us"][g] - d["t_us"][g][0]) * 1e-6
        dt = float(np.median(np.diff(t)))
        if dt <= 0.0:
            continue
        fs = 1.0 / dt
        wn = min(fs_cutoff_hz / (0.5 * fs), 0.45)
        b, a = butter(3, wn)
        padlen = min(3 * max(len(a), len(b)), max(0, len(g) - 2))

        w_pit = filtfilt(b, a, d["gyro_pit"][g], padlen=padlen)
        a_pit = np.gradient(w_pit, t)
        w_yaw = filtfilt(b, a, d["gyro_yaw"][g], padlen=padlen)
        a_yaw = np.gradient(w_yaw, t)

        n_trim = min(int(trim_sec * fs), len(g) // 6)
        sl = slice(n_trim, len(g) - n_trim) if n_trim > 0 else slice(None)

        cols["pit"].append(d["pit"][g][sl])
        cols["w_pit"].append(w_pit[sl])
        cols["a_pit"].append(a_pit[sl])
        cols["u_pit"].append(d["u_pit"][g][sl])
        cols["w_yaw"].append(w_yaw[sl])
        cols["a_yaw"].append(a_yaw[sl])
        cols["u_yaw"].append(d["u_yaw"][g][sl])

    if not cols["pit"]:
        raise ValueError(f"No valid segments loaded from {path}")

    return {k: np.concatenate(v) for k, v in cols.items()}


def _r2(y: np.ndarray, y_hat: np.ndarray) -> float:
    denom = float(np.var(y))
    return 1.0 - float(np.var(y - y_hat)) / denom if denom > 1e-12 else 0.0


def fit_pitch_gravity(sweep_csv: str, fric_eps: float, cutoff_hz: float = 15.0):
    """步骤 1：慢速双向扫角拟合重力 tau_g = -pit_lc * sin(pit + pit_theta)，
       同时在回归矩阵中带上摩擦项吸收双向迟滞。"""
    d = load_segments(sweep_csv, fs_cutoff_hz=cutoff_hz)
    # tau_g = -lc*cos(theta)*sin(pit) - lc*sin(theta)*cos(pit)
    X = np.column_stack([
        np.sin(d["pit"]),
        np.cos(d["pit"]),
        d["w_pit"],
        np.tanh(d["w_pit"] / fric_eps),
    ])
    coef, *_ = np.linalg.lstsq(X, d["u_pit"], rcond=None)
    cs, cc = float(coef[0]), float(coef[1])
    pit_lc = float(np.hypot(cs, cc))
    pit_theta = float(np.arctan2(-cc, -cs))
    return pit_lc, pit_theta, _r2(d["u_pit"], X @ coef)


def fit_pitch_dynamics(sine_csv: str, pit_lc: float, pit_theta: float,
                       fric_eps: float, cutoff_hz: float = 30.0):
    """步骤 2：扣掉重力前馈后，用多频正弦拟合 j_pit, pit_b, pit_tc。"""
    d = load_segments(sine_csv, fs_cutoff_hz=cutoff_hz)
    tau_g = -pit_lc * np.sin(d["pit"] + pit_theta)
    y = d["u_pit"] - tau_g
    X = np.column_stack([
        d["a_pit"],
        d["w_pit"],
        np.tanh(d["w_pit"] / fric_eps),
    ])
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    j_pit, pit_b, pit_tc = [float(v) for v in coef]
    return j_pit, max(pit_b, 0.0), max(pit_tc, 0.0), _r2(y, X @ coef)


def fit_yaw_dynamics(trap_csv: str, fric_eps: float, cutoff_hz: float = 25.0):
    """步骤 3：多 Pitch 角梯形扫 Yaw，拟合 J_yaw(pit) = j0 + c2*cos(2pit) + s2*sin(2pit) 与摩擦。"""
    d = load_segments(trap_csv, fs_cutoff_hz=cutoff_hz)
    c2 = np.cos(2.0 * d["pit"])
    s2 = np.sin(2.0 * d["pit"])
    X = np.column_stack([
        d["a_yaw"],
        c2 * d["a_yaw"],
        s2 * d["a_yaw"],
        d["w_yaw"],
        np.tanh(d["w_yaw"] / fric_eps),
    ])
    coef, *_ = np.linalg.lstsq(X, d["u_yaw"], rcond=None)
    j0, jc2, js2, yaw_b, yaw_tc = [float(v) for v in coef]
    return j0, jc2, js2, max(yaw_b, 0.0), max(yaw_tc, 0.0), _r2(d["u_yaw"], X @ coef)


def main():
    parser = argparse.ArgumentParser(description="Fit GimbalMbc rigid-body parameters from CSV logs.")
    parser.add_argument("--sweep", default="ident_pitch_sweep.csv", help="Pitch slow sweep CSV path")
    parser.add_argument("--sine", default="ident_pitch_sine.csv", help="Pitch multi-freq sine CSV path")
    parser.add_argument("--trap", default="ident_yaw_trap.csv", help="Yaw multi-pitch trap CSV path")
    parser.add_argument("--fric-eps", type=float, default=0.15, help="tanh smoothing threshold (rad/s)")
    args = parser.parse_args()

    pit_lc, pit_theta, r2_g = fit_pitch_gravity(args.sweep, args.fric_eps)
    j_pit, pit_b, pit_tc, r2_p = fit_pitch_dynamics(args.sine, pit_lc, pit_theta, args.fric_eps)
    j0, jc2, js2, yaw_b, yaw_tc, r2_y = fit_yaw_dynamics(args.trap, args.fric_eps)

    print(f"[Gravity] pit_lc={pit_lc:.5f}, pit_theta={pit_theta:.4f} rad (R2={r2_g:.4f})")
    print(f"[Pitch]   j_pit={j_pit:.6f}, pit_b={pit_b:.5f}, pit_tc={pit_tc:.5f} (R2={r2_p:.4f})")
    print(
        f"[Yaw]     j_yaw0={j0:.6f}, j_yaw_c2={jc2:.6f}, j_yaw_s2={js2:.6f}, "
        f"yaw_b={yaw_b:.5f}, yaw_tc={yaw_tc:.5f} (R2={r2_y:.4f})"
    )
    print("\n--- xrobot.yaml snippet ---")
    print(f"pit_lc: {pit_lc:.5f}f")
    print(f"pit_theta: {pit_theta:.4f}f")
    print("mbc:")
    print(f"  j_pit: {j_pit:.6f}f")
    print(f"  j_yaw0: {j0:.6f}f")
    print(f"  j_yaw_c2: {jc2:.6f}f")
    print(f"  j_yaw_s2: {js2:.6f}f")
    print(f"  pit_b: {pit_b:.5f}f")
    print(f"  pit_tc: {pit_tc:.5f}f")
    print(f"  yaw_b: {yaw_b:.5f}f")
    print(f"  yaw_tc: {yaw_tc:.5f}f")
    print(f"  fric_eps: {args.fric_eps:.2f}f")


if __name__ == "__main__":
    main()
