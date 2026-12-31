#!/usr/bin/env python3
"""极简 Helm 云台辨识与在线调参工具（直连 OpenOCD 读写 g_gimbal_ident / g_gimbal_ident_buf）。

严格配合 SysID/reference/gimbal-mbc-ident-pack 的原版 ident_generator.hpp 与 fit_gimbal_mbc.py：
- 零状态机、零通信协议、零拨杆联锁
- 支持 CMSIS-DAP（默认）和 J-Link，也支持 --attach 连接已有 OpenOCD TCL 端口
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ELF = ROOT / "build" / "Debug" / "CtrBoard-H7_ALL.elf"
DEFAULT_OPENOCD = ROOT / "build" / "xrdap" / "bin" / "openocd.exe"
DEFAULT_SCRIPTS = ROOT / "build" / "xrdap" / "openocd" / "scripts"
FIT_SCRIPT = ROOT / "SysID" / "reference" / "gimbal-mbc-ident-pack" / "fit_gimbal_mbc.py"

# 与 AutoGimbal.hpp 中的 GimbalIdentCtl (200 B) 和 GimbalIdentSample (32 B) 逐字节对应
CTL_FMT = struct.Struct("<2I6fi5I10fI2f2B2x21fB3x")
assert CTL_FMT.size == 200

CTL_FIELDS = (
    "cmd", "decim", "speed", "accel", "freq_hz", "amp", "pit_center", "pit_margin", "cycles",
    "active", "count", "capacity", "mode", "ready",
    "pit_lo", "pit_hi", "cur_pit", "cur_yaw", "cur_wpit", "cur_wyaw",
    "cur_gyro_z", "cur_yaw_momega", "cur_eff_pit", "cur_eff_yaw",
    "apply_params", "pit_lc", "pit_theta",
    "enable_pit", "enable_yaw",
    "j_pit", "j_yaw0", "j_yaw_c2", "j_yaw_s2",
    "pit_kp", "pit_kd", "pit_wo", "pit_wmax",
    "yaw_kp", "yaw_kd", "yaw_wo", "yaw_wmax",
    "pit_b", "pit_tc", "yaw_b", "yaw_tc", "fric_eps",
    "pit_torque_max", "yaw_torque_max", "pit_yaw_acc", "base_tau",
    "coupling",
)
assert len(CTL_FIELDS) == 51

SAMPLE_FMT = struct.Struct("<2I6f")
assert SAMPLE_FMT.size == 32
CSV_HEADER = ["t_us", "active", "pit", "yaw", "gyro_pit", "gyro_yaw", "u_pit", "u_yaw"]

TUNABLE_BOOLS = {"enable_pit", "enable_yaw", "coupling"}
TUNABLE_FLOATS = {
    "pit_lc", "pit_theta", "j_pit", "j_yaw0", "j_yaw_c2", "j_yaw_s2",
    "pit_kp", "pit_kd", "pit_wo", "pit_wmax",
    "yaw_kp", "yaw_kd", "yaw_wo", "yaw_wmax",
    "pit_b", "pit_tc", "yaw_b", "yaw_tc", "fric_eps",
    "pit_torque_max", "yaw_torque_max", "pit_yaw_acc", "base_tau",
}
MODE_NAMES = {0: "RELAX", 1: "COMMON", 2: "AUTOPATROL", 3: "LOW_SENS"}


def find_symbols(elf: Path) -> tuple[int, int]:
    nm = shutil.which("arm-none-eabi-nm") or "arm-none-eabi-nm"
    out = subprocess.check_output([nm, "--defined-only", str(elf)], text=True)
    syms: dict[str, int] = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[2] in ("g_gimbal_ident", "g_gimbal_ident_buf"):
            syms[parts[2]] = int(parts[0], 16)
    if len(syms) != 2:
        raise RuntimeError(
            f"在 {elf} 中未找到 g_gimbal_ident / g_gimbal_ident_buf，请确认已用 -DGIMBAL_IDENT_SIMPLE=ON 编译"
        )
    return syms["g_gimbal_ident"], syms["g_gimbal_ident_buf"]


def pick_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def probe_args(probe: str, speed: int) -> list[str]:
    cfg = "interface/cmsis-dap.cfg" if probe == "cmsis-dap" else "interface/jlink.cfg"
    return [
        "-s", str(DEFAULT_SCRIPTS),
        "-f", cfg,
        "-c", "transport select swd",
        "-f", "target/stm32h7x.cfg",
        "-c", f"adapter speed {speed}",
        "-c", "gdb port disabled",
        "-c", "telnet port disabled",
    ]


class OpenOCD:
    def __init__(self, probe: str, speed: int, attach_port: int | None):
        self.proc: subprocess.Popen[str] | None = None
        self.sock: socket.socket | None = None
        if attach_port is not None:
            self.port = attach_port
        else:
            if not DEFAULT_OPENOCD.exists():
                raise FileNotFoundError(f"未找到 OpenOCD: {DEFAULT_OPENOCD}")
            self.port = pick_free_port()
            cmd = [str(DEFAULT_OPENOCD), *probe_args(probe, speed),
                   "-c", f"tcl port {self.port}", "-c", "init"]
            self.proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
            )

    def __enter__(self) -> "OpenOCD":
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            if self.proc is not None and self.proc.poll() is not None:
                log = self.proc.stdout.read() if self.proc.stdout else ""
                raise RuntimeError(f"OpenOCD 启动失败:\n{log}")
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=1.0)
                s.settimeout(5.0)
                self.sock = s
                return self
            except OSError:
                time.sleep(0.1)
        self.close()
        raise TimeoutError(f"连接 OpenOCD TCL 端口 {self.port} 超时")

    def __exit__(self, *_exc) -> None:
        self.close()

    def close(self) -> None:
        if self.sock is not None:
            try:
                if self.proc is not None:
                    self.rpc("shutdown")
            except OSError:
                pass
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.proc is not None:
            try:
                self.proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
            self.proc = None

    def rpc(self, command: str) -> str:
        assert self.sock is not None
        self.sock.sendall(command.encode("ascii") + b"\x1a")
        chunks = []
        while True:
            data = self.sock.recv(65536)
            if not data:
                raise ConnectionError("OpenOCD TCL 连接中断")
            pos = data.find(b"\x1a")
            if pos >= 0:
                chunks.append(data[:pos])
                break
            chunks.append(data)
        return b"".join(chunks).decode("utf-8", errors="replace").strip()

    def read_bytes(self, addr: int, nbytes: int) -> bytes:
        assert nbytes % 4 == 0
        total_words = nbytes // 4
        out = bytearray()
        offset = 0
        chunk_words = 512
        while offset < total_words:
            n = min(chunk_words, total_words - offset)
            reply = self.rpc(f"read_memory {addr + offset * 4:#x} 32 {n}")
            words = [int(w, 0) for w in reply.split()]
            if len(words) != n:
                raise IOError(f"read_memory @ {addr + offset * 4:#x}: 期望 {n} 字，收到 {len(words)}")
            out.extend(struct.pack(f"<{n}I", *words))
            offset += n
        return bytes(out)

    def write_bytes(self, addr: int, data: bytes) -> None:
        assert len(data) % 4 == 0
        words = struct.unpack(f"<{len(data) // 4}I", data)
        body = " ".join(f"{w:#x}" for w in words)
        self.rpc(f"write_memory {addr:#x} 32 {{{body}}}")

    def read_ctl(self, addr: int) -> dict:
        vals = CTL_FMT.unpack(self.read_bytes(addr, CTL_FMT.size))
        return dict(zip(CTL_FIELDS, vals, strict=True))

    def write_ctl_words(self, addr: int, offset: int, fmt: str, *values) -> None:
        self.write_bytes(addr + offset, struct.pack(fmt, *values))


def apply_params(ocd: OpenOCD, ctl_addr: int, updates: dict[str, float | int]) -> dict:
    ctl = ocd.read_ctl(ctl_addr)
    for k, v in updates.items():
        if k in TUNABLE_BOOLS:
            ctl[k] = 1 if int(v) else 0
        elif k in TUNABLE_FLOATS:
            ctl[k] = float(v)
        else:
            raise ValueError(f"不支持的参数名: {k}")
    ctl["apply_params"] = 1
    packed = CTL_FMT.pack(*(ctl[f] for f in CTL_FIELDS))
    # 只写 apply_params(offset 96) 及后面的 pit_lc/pit_theta/mbc，避免覆写实时遥测区
    # 先写 pit_lc..mbc(offset 100..200)，再写 apply_params=1(offset 96)
    ocd.write_bytes(ctl_addr + 100, packed[100:])
    ocd.write_ctl_words(ctl_addr, 96, "<I", 1)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        cur = ocd.read_ctl(ctl_addr)
        if cur["apply_params"] == 0:
            return cur
        if cur["apply_params"] == 2:
            raise RuntimeError("参数被 AutoGimbalMbc::Valid() 拒绝（例如启用的轴惯量<=0 或增益非法）")
        time.sleep(0.02)
    raise TimeoutError("等待 MCU 应用参数超时")


def hold_pitch(ocd: OpenOCD, ctl_addr: int, pit_rad: float, settle_s: float = 0.6) -> None:
    # pit_center @ offset 24, cmd @ offset 0
    ocd.write_ctl_words(ctl_addr, 24, "<f", float(pit_rad))
    ocd.write_ctl_words(ctl_addr, 0, "<I", 5)
    time.sleep(settle_s)


def run_segment(
    ocd: OpenOCD,
    ctl_addr: int,
    buf_addr: int,
    *,
    cmd_id: int,
    decim: int,
    speed: float = 0.08,
    accel: float = 10.0,
    freq_hz: float = 1.5,
    amp: float = 0.06,
    pit_center: float = 0.0,
    cycles: int = 2,
    timeout_s: float = 45.0,
    label: str = "",
) -> list[tuple]:
    # 先写 decim..cycles (offset 4..36)，最后写 cmd (offset 0) 触发
    ocd.write_ctl_words(
        ctl_addr, 4, "<I6fi",
        int(decim), float(speed), float(accel), float(freq_hz),
        float(amp), float(pit_center), 0.04, int(cycles),
    )
    ocd.write_ctl_words(ctl_addr, 0, "<I", int(cmd_id))
    time.sleep(0.05)

    t0 = time.monotonic()
    while True:
        ctl = ocd.read_ctl(ctl_addr)
        if ctl["ready"] == 0:
            raise RuntimeError("云台进入 RELAX 或保护停控，采集中止")
        if ctl["cmd"] == 0 and ctl["active"] == 0:
            break
        if time.monotonic() - t0 > timeout_s:
            ocd.write_ctl_words(ctl_addr, 0, "<I", 4)
            raise TimeoutError(f"{label} 超时 ({timeout_s:.1f}s)")
        time.sleep(0.1)

    count = int(ctl["count"])
    if count <= 0:
        raise RuntimeError(f"{label} 未采到有效样本 (count=0)")
    raw = ocd.read_bytes(buf_addr, count * SAMPLE_FMT.size)
    rows = [SAMPLE_FMT.unpack_from(raw, i * SAMPLE_FMT.size) for i in range(count)]
    print(f"  [OK] {label}: {count} samples ({time.monotonic() - t0:.1f}s)")
    return rows


def write_csv(path: Path, segments: list[list[tuple]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        for seg in segments:
            for r in seg:
                w.writerow([r[0], r[1], f"{r[2]:.6f}", f"{r[3]:.6f}",
                            f"{r[4]:.6f}", f"{r[5]:.6f}", f"{r[6]:.6f}", f"{r[7]:.6f}"])
            if seg and seg[-1][1] != 0:
                last = seg[-1]
                w.writerow([last[0] + 1000, 0, f"{last[2]:.6f}", f"{last[3]:.6f}",
                            "0.000000", "0.000000", "0.000000", "0.000000"])
    print(f"-> 已保存 {path}")


def cmd_status(ocd: OpenOCD, ctl_addr: int) -> None:
    c = ocd.read_ctl(ctl_addr)
    mode = MODE_NAMES.get(c["mode"], str(c["mode"]))
    print(f"Mode={mode} ready={c['ready']} active={c['active']} count={c['count']}/{c['capacity']}")
    print(f"SafePitch=[{c['pit_lo']:.4f}, {c['pit_hi']:.4f}] rad (margin={c['pit_margin']:.3f})")
    print(
        f"State: pit={c['cur_pit']:.4f} yaw={c['cur_yaw']:.4f} "
        f"wpit={c['cur_wpit']:.4f} wyaw={c['cur_wyaw']:.4f} "
        f"eff_pit={c['cur_eff_pit']:.4f} eff_yaw={c['cur_eff_yaw']:.4f}"
    )
    print(
        f"SignCheck(开base_tau前核对同号): gyro_z={c['cur_gyro_z']:+.4f}  "
        f"motor_yaw.omega={c['cur_yaw_momega']:+.4f}"
    )
    print(
        f"Gravity: pit_lc={c['pit_lc']:.5f} pit_theta={c['pit_theta']:.4f} | "
        f"MBC: en_pit={c['enable_pit']} en_yaw={c['enable_yaw']} "
        f"coupling={c['coupling']} base_tau={c['base_tau']:.4f}"
    )
    print(
        f"  Pitch: J={c['j_pit']:.6f} kp={c['pit_kp']:.1f} kd={c['pit_kd']:.2f} "
        f"wo={c['pit_wo']:.1f} b={c['pit_b']:.5f} tc={c['pit_tc']:.5f}"
    )
    print(
        f"  Yaw:   J0={c['j_yaw0']:.6f} c2={c['j_yaw_c2']:.6f} s2={c['j_yaw_s2']:.6f} "
        f"kp={c['yaw_kp']:.1f} kd={c['yaw_kd']:.2f} wo={c['yaw_wo']:.1f} "
        f"b={c['yaw_b']:.5f} tc={c['yaw_tc']:.5f}"
    )


def cmd_gravity(ocd: OpenOCD, ctl_addr: int, points: int, apply: bool) -> None:
    import numpy as np

    c = ocd.read_ctl(ctl_addr)
    if c["ready"] == 0:
        raise RuntimeError("请先把左拨杆拨到中档 (COMMON) 使能云台 PID，再运行重力标定")
    apply_params(ocd, ctl_addr, {"enable_pit": 0, "enable_yaw": 0, "pit_lc": 0.0, "pit_theta": 0.0})
    lo, hi = c["pit_lo"] + 0.02, c["pit_hi"] - 0.02
    targets = np.linspace(lo, hi, max(3, points))
    pits, taus = [], []
    for tgt in targets:
        hold_pitch(ocd, ctl_addr, float(tgt), settle_s=1.2)
        ps, us = [], []
        for _ in range(10):
            s = ocd.read_ctl(ctl_addr)
            ps.append(s["cur_pit"])
            us.append(s["cur_eff_pit"])
            time.sleep(0.03)
        pm, um = float(np.mean(ps)), float(np.mean(us))
        pits.append(pm)
        taus.append(um)
        print(f"  target={tgt:+.4f} -> pit={pm:+.4f} rad, eff_pit={um:+.4f} N*m")

    p_arr = np.array(pits)
    u_arr = np.array(taus)
    X = np.column_stack([np.sin(p_arr), np.cos(p_arr)])
    coef, *_ = np.linalg.lstsq(X, u_arr, rcond=None)
    cs, cc = float(coef[0]), float(coef[1])
    pit_lc = float(math.hypot(cs, cc))
    pit_theta = float(math.atan2(-cc, -cs))
    u_hat = X @ coef
    r2 = 1.0 - float(np.var(u_arr - u_hat)) / max(float(np.var(u_arr)), 1e-12)
    print(f"[Static Gravity] pit_lc={pit_lc:.5f}, pit_theta={pit_theta:.4f} rad (R2={r2:.4f})")
    if apply:
        apply_params(ocd, ctl_addr, {"pit_lc": pit_lc, "pit_theta": pit_theta})
        print("-> 已写入 RAM 生效，可手推/微调验证重力失重手感")


def cmd_collect(ocd: OpenOCD, ctl_addr: int, buf_addr: int, which: str, out_dir: Path) -> None:
    c = ocd.read_ctl(ctl_addr)
    if c["ready"] == 0:
        raise RuntimeError("请先把左拨杆拨到中档 (COMMON) 使能现有 PID，再采集数据")

    # 采数阶段关闭 MBC 与重力前馈，纯 PID 跟踪 StepIdent（按 README 第 2 节）
    apply_params(ocd, ctl_addr, {"enable_pit": 0, "enable_yaw": 0, "pit_lc": 0.0, "pit_theta": 0.0})
    c = ocd.read_ctl(ctl_addr)
    lo, hi = float(c["pit_lo"]), float(c["pit_hi"])
    mid = 0.5 * (lo + hi)
    half = 0.5 * (hi - lo)
    print(f"使用安全 Pitch 区间 [{lo:.4f}, {hi:.4f}] rad (mid={mid:.4f})")

    if which in ("sweep", "all"):
        print("\n[1/3] Pitch 慢速/中速往复扫角 -> ident_pitch_sweep.csv")
        segs = [
            run_segment(ocd, ctl_addr, buf_addr, cmd_id=1, decim=4,
                        speed=0.08, cycles=2, timeout_s=50.0, label="sweep 0.08 rad/s x2 (250Hz)"),
            run_segment(ocd, ctl_addr, buf_addr, cmd_id=1, decim=4,
                        speed=0.20, cycles=3, timeout_s=35.0, label="sweep 0.20 rad/s x3 (250Hz)"),
        ]
        write_csv(out_dir / "ident_pitch_sweep.csv", segs)

    if which in ("sine", "all"):
        print("\n[2/3] Pitch 多频正弦 -> ident_pitch_sine.csv")
        segs = []
        off = min(0.10, max(0.04, half - 0.05))
        plan = [
            (mid, 1.5, min(0.06, half - 0.01), 8),
            (mid, 3.0, min(0.04, half - 0.01), 10),
            (mid, 5.0, min(0.025, half - 0.01), 12),
            (mid - off, 2.5, min(0.04, half - off - 0.005), 8),
            (mid + off, 2.5, min(0.04, half - off - 0.005), 8),
        ]
        for center, freq, amp, cyc in plan:
            if amp < 0.015:
                continue
            hold_pitch(ocd, ctl_addr, center, settle_s=0.5)
            segs.append(run_segment(
                ocd, ctl_addr, buf_addr, cmd_id=2, decim=1,
                pit_center=center, freq_hz=freq, amp=amp, cycles=cyc,
                timeout_s=20.0, label=f"sine c={center:+.3f} f={freq}Hz a={amp:.3f} x{cyc}",
            ))
        write_csv(out_dir / "ident_pitch_sine.csv", segs)

    if which in ("trap", "all"):
        print("\n[3/3] 多 Pitch 角 Yaw 梯形往复 -> ident_yaw_trap.csv")
        segs = []
        p_lo, p_hi = lo + 0.02, hi - 0.02
        pitch_angles = [p_lo + (p_hi - p_lo) * i / 3.0 for i in range(4)]
        for pit in pitch_angles:
            hold_pitch(ocd, ctl_addr, pit, settle_s=0.7)
            segs.append(run_segment(
                ocd, ctl_addr, buf_addr, cmd_id=3, decim=1,
                pit_center=pit, speed=2.0, accel=10.0, amp=0.8, cycles=2,
                timeout_s=20.0, label=f"yaw_trap pit={pit:+.3f} v=2.0 a=10.0 +/-0.8 x2",
            ))
        write_csv(out_dir / "ident_yaw_trap.csv", segs)

    if which == "all" and FIT_SCRIPT.exists():
        print("\n=== 运行原版 fit_gimbal_mbc.py ===")
        subprocess.run([
            sys.executable, str(FIT_SCRIPT),
            "--sweep", str(out_dir / "ident_pitch_sweep.csv"),
            "--sine", str(out_dir / "ident_pitch_sine.csv"),
            "--trap", str(out_dir / "ident_yaw_trap.csv"),
        ], check=False)


def cmd_flash(elf: Path, probe: str, speed: int) -> None:
    if not DEFAULT_OPENOCD.exists():
        raise FileNotFoundError(f"未找到 OpenOCD: {DEFAULT_OPENOCD}")
    resolved = elf.resolve().as_posix()
    cmd = [
        str(DEFAULT_OPENOCD), *probe_args(probe, speed),
        "-c", "tcl port disabled",
        "-c", f"program {{{resolved}}} verify reset exit",
    ]
    subprocess.run(cmd, check=True)


def parse_kv(pairs: list[str]) -> dict[str, float | int]:
    out: dict[str, float | int] = {}
    for item in pairs:
        if "=" not in item:
            raise ValueError(f"参数格式应为 key=value，收到: {item}")
        k, v = item.split("=", 1)
        if k in TUNABLE_BOOLS:
            out[k] = 1 if v.lower() in ("1", "true", "on", "yes") else 0
        elif k in TUNABLE_FLOATS:
            out[k] = float(v)
        else:
            raise ValueError(f"未知可调参数: {k}")
    return out


def main() -> None:
    p = argparse.ArgumentParser(description="Helm 极简云台辨识与在线调参工具")
    p.add_argument("--elf", type=Path, default=DEFAULT_ELF, help="固件 ELF 路径")
    p.add_argument("--probe", choices=("cmsis-dap", "jlink"), default="cmsis-dap")
    p.add_argument("--speed", type=int, default=4000, help="SWD 时钟 kHz")
    p.add_argument("--attach", type=int, default=None, help="连接已有 OpenOCD TCL 端口")

    sub = p.add_subparsers(dest="action", required=True)
    sub.add_parser("status", help="查看当前姿态、安全 Pitch 范围、方向核对和 MBC 参数")
    sub.add_parser("stop", help="立即停止当前激励 (cmd=4)")

    p_g = sub.add_parser("gravity", help="5 点静态重力标定并拟合 pit_lc / pit_theta")
    p_g.add_argument("--points", type=int, default=5)
    p_g.add_argument("--apply", action="store_true", help="拟合后立即写入 RAM")

    p_c = sub.add_parser("collect", help="按原版 README 采集 3 组 CSV 并调用 fit_gimbal_mbc.py")
    p_c.add_argument("--which", choices=("sweep", "sine", "trap", "all"), default="all")
    p_c.add_argument("--out-dir", type=Path, default=ROOT / "build" / "ident_csv")

    p_s = sub.add_parser("set", help="在线改 RAM 参数（无需拨 RELAX，支持单轴切换 MBC）")
    p_s.add_argument("pairs", nargs="+", help="形如 enable_pit=1 j_pit=0.008 pit_kp=200 pit_kd=24")

    sub.add_parser("flash", help="用 OpenOCD 烧录固件 ELF")

    args = p.parse_args()
    if args.action == "flash":
        cmd_flash(args.elf, args.probe, args.speed)
        return

    ctl_addr, buf_addr = find_symbols(args.elf)
    with OpenOCD(args.probe, args.speed, args.attach) as ocd:
        if args.action == "status":
            cmd_status(ocd, ctl_addr)
        elif args.action == "stop":
            ocd.write_ctl_words(ctl_addr, 0, "<I", 4)
            print("-> 已发送停止指令 (cmd=4)")
        elif args.action == "gravity":
            cmd_gravity(ocd, ctl_addr, args.points, args.apply)
        elif args.action == "collect":
            cmd_collect(ocd, ctl_addr, buf_addr, args.which, args.out_dir)
        elif args.action == "set":
            apply_params(ocd, ctl_addr, parse_kv(args.pairs))
            cmd_status(ocd, ctl_addr)


if __name__ == "__main__":
    main()
