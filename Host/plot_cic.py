#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CIC 测试数据（CICxxxx.BIN）波形绘图工具

固件文件格式（小端，结构体 pack(1)）：
    64 字节  CicHeader
    每个脉冲：
        4 x 8 字节事件：sample:u32, phase:u8, code_hi:u8, code:u16
        spp x 2 字节原始 ADC（flags & 1 时存在）

时间轴以 phase-1 事件（阴极相起点，默认第 1000 个样本）为 0。

SD 卡记录：
    每个 CICxxxx.BIN 是一次 trial（一个电流点），里面是 n_pulses 个
    同电流的脉冲；自动搜索时每个电流点一个文件，最后一份文件是最后一次
    trial（不一定是最终安全点）。

用法：
    python plot_cic.py CIC0003.BIN
    python plot_cic.py CIC0001.BIN CIC0002.BIN CIC0003.BIN
    python plot_cic.py CIC0011.BIN --duration 3        # 只画 0~3 ms
    python plot_cic.py CIC0011.BIN --pre 0.5           # 只保留刺激前 0.5 ms 基线
    python plot_cic.py CIC0011.BIN --last 5            # 只用最后 5 个脉冲平均
    python plot_cic.py CIC0003.BIN --zero 1633 --unit v --show
    python plot_cic.py CIC0003.BIN --rsense 5000

默认横轴是整段 6.144 ms；--duration 以 phase-1 起点为 0，只画到该时刻。
下面板的电流由 DAC 码相对 dac_ref 换算，单位 uA。

依赖：numpy、matplotlib
"""

from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# CicHeader，共 64 字节
HDR = struct.Struct("<4sHHIIHHHHHHffhhhHHI14s")
# CicEvent，共 8 字节
EVT = struct.Struct("<IBBH")
EVENTS_PER_PULSE = 4
HEADER_SIZE = HDR.size
assert HEADER_SIZE == 64


@dataclass
class CicFile:
    path: Path
    magic: bytes
    version: int
    fs: float
    n_samples: int
    n_events: int
    tp_us: int
    td_us: int
    ta_us: int
    freq_hz: int
    n_pulses: int
    area_cm2: float
    i_safe_ua: float
    emc_mv: int          # 固件里存的是限值，不是实测值
    ema_mv: int
    baseline_mv: int
    dac_ref: int
    flags: int
    pulses: list


def load_cic(path: str | Path) -> CicFile:
    p = Path(path)
    data = p.read_bytes()
    if len(data) < HEADER_SIZE:
        raise ValueError(f"{p}: 文件不足 {HEADER_SIZE} 字节，不像 CIC 数据")

    (magic, version, header_len, fs, n_samples, n_events, tp, td, ta, freq,
     n_pulses, area, i_safe, emc, ema, baseline, dac_ref, flags, crc,
     reserved) = HDR.unpack_from(data, 0)

    if magic != b"CIC1":
        raise ValueError(f"{p}: magic={magic!r}，不是 CIC1 文件")
    if version != 1 or header_len != HEADER_SIZE or fs <= 0:
        raise ValueError(f"{p}: 不支持的 CIC 文件头")
    if n_pulses <= 0:
        raise ValueError(f"{p}: n_pulses={n_pulses}")

    has_raw = bool(flags & 0x01)
    if has_raw and (n_samples == 0 or n_samples % n_pulses):
        raise ValueError(f"{p}: 原始采样数与脉冲数不符")
    spp = (n_samples // n_pulses) if (has_raw and n_samples) else 0
    rec = EVENTS_PER_PULSE * EVT.size + (spp * 2 if has_raw else 0)
    need = HEADER_SIZE + n_pulses * rec
    if len(data) < need:
        raise ValueError(
            f"{p}: 长度 {len(data)} 字节 < 期望 {need} 字节"
            f"（n_pulses={n_pulses}, spp={spp}, flags=0x{flags:04X}）"
        )

    pulses = []
    off = HEADER_SIZE
    for _ in range(n_pulses):
        evs = [EVT.unpack_from(data, off + i * EVT.size) for i in range(EVENTS_PER_PULSE)]
        off += EVENTS_PER_PULSE * EVT.size
        if has_raw and spp:
            raw = np.frombuffer(data, dtype="<u2", count=spp, offset=off).astype(np.uint16)
            off += spp * 2
        else:
            raw = None
        pulses.append((evs, raw))

    return CicFile(p, magic, version, fs, n_samples, n_events, tp, td, ta, freq,
                   n_pulses, area, i_safe, emc, ema, baseline, dac_ref, flags, pulses)


def to_voltage(raw: np.ndarray, vref_mv: float, zero_mv: float) -> np.ndarray:
    """ADC 码 -> 相对 zero_mv 的电压（mV）。"""
    return raw.astype(np.float64) * vref_mv / 4096.0 - zero_mv


def pulse_matrix(cf: CicFile, vref_mv: float, zero_mv: float,
                 index: int | None = None, last: int | None = None) -> np.ndarray:
    if not (cf.flags & 0x01) or cf.n_samples == 0:
        raise ValueError(
            f"{cf.path.name}: flags=0x{cf.flags:04X}，没有保存原始 ADC（save_raw=0）"
        )
    if index is not None:
        if not (0 <= index < cf.n_pulses):
            raise ValueError(f"--pulse {index} 超出范围（0..{cf.n_pulses-1}）")
        idx = [index]
    else:
        n = cf.n_pulses
        if last is not None:
            n = max(1, min(int(last), cf.n_pulses))
        idx = range(cf.n_pulses - n, cf.n_pulses)
    rows = [to_voltage(cf.pulses[i][1], vref_mv, zero_mv) for i in idx]
    return np.vstack(rows)


def time_axis(cf: CicFile, spp: int, pulse: int = 0) -> np.ndarray:
    ev0 = cf.pulses[pulse][0][0][0]
    return (np.arange(spp) - ev0) / cf.fs * 1000.0  # ms


def full_window(cf: CicFile, spp: int) -> tuple[float, float]:
    """默认窗口：从 phase-1 前的预触发一直到最后一点。"""
    ev0 = cf.pulses[0][0][0][0]
    return -ev0 / cf.fs * 1000.0, (spp - ev0) / cf.fs * 1000.0


def plot_window(cf: CicFile, args, spp: int) -> tuple[float, float]:
    if args.window is not None:
        return args.window
    tmin, tend = full_window(cf, spp)
    if args.pre is not None:
        # tmin 是负的（预触发），-tmin 就是完整参考段长度
        pre = max(0.0, min(float(args.pre), -tmin))
        tmin = -pre
    if args.duration is not None:
        return tmin, min(max(0.01, float(args.duration)), tend)
    return tmin, tend


def sense_resistance(cf: CicFile, override: float | None = None) -> float:
    if override is not None:
        return override
    return 2000.0 if cf.flags & 0x02 else 5000.0


def current_ua(code: int, mid: int, vref_mv: float, rsense: float) -> float:
    """DAC 码相对 dac_ref 的差 -> 电流（uA）。"""
    return (code - mid) * vref_mv / 4096.0 / rsense * 1000.0


def describe(cf: CicFile, mat: np.ndarray, unit: str,
             vref_mv: float, rsense: float) -> str:
    evs = cf.pulses[0][0]
    spp = mat.shape[1]
    mean = mat.mean(axis=0)
    base = mean[:min(800, evs[0][0])].mean()
    p1 = mean[evs[0][0]:evs[1][0] + 1]
    p3 = mean[evs[2][0]:evs[3][0] + 1]
    div = 1000.0 if unit == "v" else 1.0
    u = "V" if unit == "v" else "mV"
    mid = cf.dac_ref if cf.dac_ref else evs[1][3]
    i1 = current_ua(evs[0][3], mid, vref_mv, rsense)
    i3 = current_ua(evs[2][3], mid, vref_mv, rsense)

    used = mat.shape[0]
    used_txt = f"pulses in file {cf.n_pulses}, used {used}"
    if used < cf.n_pulses:
        used_txt += f" (last {used})"

    lines = [
        f"=== {cf.path.name} ===",
        f"  magic {cf.magic.decode(errors='replace')}  version {cf.version}  fs {cf.fs/1e6:.3f} MHz",
        f"  {used_txt}",
        f"  samples/pulse {spp}  ({spp/cf.fs*1000:.3f} ms)",
        f"  TP/TD/TA {cf.tp_us}/{cf.td_us}/{cf.ta_us} us  freq {cf.freq_hz} Hz  area {cf.area_cm2:.4f} cm2",
        f"  Iset {cf.i_safe_ua:.1f} uA  dac_ref {mid}  flags 0x{cf.flags:04X}",
        f"  events(sample): {evs[0][0]} {evs[1][0]} {evs[2][0]} {evs[3][0]}",
        f"  DAC codes:      {evs[0][3]} {evs[1][3]} {evs[2][3]} {evs[3][3]}",
        f"  command current {i1:+.1f} / {i3:+.1f} uA  (Rsense {rsense:.0f} ohm)",
        f"  baseline {base/div:+.2f} {u}",
        f"  phase1 min/max {p1.min()/div:+.2f} / {p1.max()/div:+.2f} {u}",
        f"  phase3 min/max {p3.min()/div:+.2f} / {p3.max()/div:+.2f} {u}",
        f"  overall min/max {mean.min()/div:+.2f} / {mean.max()/div:+.2f} {u}",
    ]
    if cf.i_safe_ua > 0 and abs(abs(i1) - cf.i_safe_ua) > max(2.0, 0.02 * cf.i_safe_ua):
        lines.append(
            f"  WARNING: Iset {cf.i_safe_ua:.1f} uA vs DAC command {abs(i1):.1f} uA"
        )
    return "\n".join(lines)


def draw_single(fig, cf: CicFile, args) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    index = args.pulse
    if index is not None and not (0 <= index < cf.n_pulses):
        raise ValueError(f"--pulse {index} 超出范围（0..{cf.n_pulses-1}）")

    mat = pulse_matrix(cf, args.vref, args.zero, index, args.last)
    spp = mat.shape[1]
    evs = cf.pulses[0 if index is None else index][0]
    t = time_axis(cf, spp, 0 if index is None else index)
    mean = mat.mean(axis=0)
    std = mat.std(axis=0)
    div = 1000.0 if args.unit == "v" else 1.0
    unit = "V" if args.unit == "v" else "mV"

    fig.clear()
    ax, axd = fig.subplots(
        2, 1, sharex=True,
        gridspec_kw={"height_ratios": [3, 1]},
    )

    # 每个脉冲 + 均值 + 1 sigma
    if index is None:
        for row in mat:
            ax.plot(t, row / div, color="0.72", lw=0.5, alpha=0.55, zorder=1)
        ax.plot(t, mean / div, color="C0", lw=1.8, zorder=3, label="mean")
        ax.fill_between(t, (mean - std) / div, (mean + std) / div,
                        color="C0", alpha=0.15, lw=0, zorder=2, label="+/-1 sigma")
    else:
        ax.plot(t, mat[0] / div, color="C0", lw=1.5, label=f"pulse {index}")

    # 相位窗口
    tb = [(e[0] - evs[0][0]) / cf.fs * 1000.0 for e in evs]
    ax.axvspan(tb[0], tb[1], color="tab:red", alpha=0.07, lw=0)
    ax.axvspan(tb[2], tb[3], color="tab:blue", alpha=0.07, lw=0)
    for x in tb:
        ax.axvline(x, color="0.45", ls="--", lw=0.8, zorder=0)

    base = mean[:min(800, evs[0][0])].mean()
    p1 = mean[evs[0][0]:evs[1][0] + 1]
    p3 = mean[evs[2][0]:evs[3][0] + 1]
    mid = cf.dac_ref if cf.dac_ref else evs[1][3]
    rsense = sense_resistance(cf, args.rsense)
    i1 = current_ua(evs[0][3], mid, args.vref, rsense)
    i3 = current_ua(evs[2][3], mid, args.vref, rsense)
    info = (
        f"{cf.path.name}\n"
        f"Iset {cf.i_safe_ua:.1f} uA   N={mat.shape[0]}/{cf.n_pulses}\n"
        f"Icmd {i1:+.0f} / {i3:+.0f} uA\n"
        f"TP/TD/TA {cf.tp_us}/{cf.td_us}/{cf.ta_us} us\n"
        f"baseline {base/div:+.2f} {unit}\n"
        f"P1 {p1.min()/div:+.2f} .. {p1.max()/div:+.2f} {unit}\n"
        f"P3 {p3.min()/div:+.2f} .. {p3.max()/div:+.2f} {unit}"
    )
    ax.text(0.015, 0.985, info, transform=ax.transAxes, va="top", fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="0.8", alpha=0.9))

    # DAC 命令换算成绝对电流（uA）
    codes = np.full(spp, float(mid))
    for a, b, code in ((evs[0][0], evs[1][0], evs[0][3]),
                       (evs[2][0], evs[3][0], evs[2][3])):
        a = max(0, min(int(a), spp))
        b = max(0, min(int(b) + 1, spp))
        codes[a:b] = code
    cur = current_ua(codes, mid, args.vref, rsense)
    axd.step(t, cur, where="post", color="C1", lw=1.2)
    axd.axhline(0, color="0.7", lw=0.6)
    axd.set_ylabel("Current (uA)")
    axd.grid(True, ls=":", alpha=0.4)

    tmin, tmax = plot_window(cf, args, spp)
    ax.set_xlim(tmin, tmax)
    ax.grid(True, ls=":", alpha=0.4)
    ax.set_ylabel(f"Voltage ({unit})")
    axd.set_xlabel("Time from phase-1 onset (ms)")
    title = f"CIC waveform - {cf.path.name}"
    if index is not None:
        title += f" (pulse {index})"
    ax.set_title(title)
    ax.legend(loc="lower right", fontsize=8)

    fig.tight_layout()
    return t, mean, std


def save_waveform_csv(path, columns) -> None:
    np.savetxt(path, np.column_stack(columns), delimiter=",",
               header="time_ms,mean_mV,std_mV", comments="")


def plot_single(plt, cf: CicFile, args) -> Path:
    fig = plt.figure(figsize=(12, 7))
    columns = draw_single(fig, cf, args)
    out = Path(args.out) if args.out else cf.path.with_name(cf.path.stem + "_waveform.png")
    fig.savefig(out, dpi=150)
    if args.show:
        plt.show()
    plt.close(fig)

    if args.csv:
        csv = out.with_suffix(".csv")
        save_waveform_csv(csv, columns)
        print(f"  saved {csv}")
    return out


def draw_compare(fig, files: list[CicFile], args) -> None:
    fig.clear()
    ax = fig.subplots()
    div = 1000.0 if args.unit == "v" else 1.0
    unit = "V" if args.unit == "v" else "mV"

    for cf in files:
        mat = pulse_matrix(cf, args.vref, args.zero, None, args.last)
        mean = mat.mean(axis=0)
        t = time_axis(cf, mat.shape[1])
        label = f"{cf.path.name}  Iset {cf.i_safe_ua:.1f} uA  N={mat.shape[0]}/{cf.n_pulses}"
        ax.plot(t, mean / div, lw=1.4, label=label)

    tmin, tmax = plot_window(files[0], args, len(files[0].pulses[0][1]))
    ax.set_xlim(tmin, tmax)
    ax.grid(True, ls=":", alpha=0.4)
    ax.set_xlabel("Time from phase-1 onset (ms)")
    ax.set_ylabel(f"Voltage ({unit})")
    ax.set_title("CIC waveform comparison (mean of selected pulses)")
    ax.legend(fontsize=8)
    fig.tight_layout()


def plot_compare(plt, files: list[CicFile], args) -> Path:
    fig = plt.figure(figsize=(12, 6))
    draw_compare(fig, files, args)

    out = Path(args.out) if args.out else files[0].path.with_name("cic_compare.png")
    fig.savefig(out, dpi=150)
    if args.show:
        plt.show()
    plt.close(fig)
    return out


def parse_window(text: str) -> tuple[float, float]:
    try:
        a, b = [float(x) for x in text.replace(" ", "").split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("--window needs 'tmin,tmax', e.g. -1,2") from exc
    if b <= a:
        a, b = b, a
    return a, b


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Plot CICxxxx.BIN waveforms (STM32G474 CIC tester).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("files", nargs="*", help="CICxxxx.BIN files")
    ap.add_argument("--zero", type=float, default=1650.0,
                    help="ADC zero offset in mV (1650 = 1.6500 V, 1633 = measured reference)")
    ap.add_argument("--vref", type=float, default=3300.0,
                    help="ADC full-scale in mV")
    ap.add_argument("--unit", choices=("mv", "v"), default="mv",
                    help="y-axis unit")
    ap.add_argument("--pulse", type=int, default=None,
                    help="plot one pulse (0-based) instead of all pulses")
    ap.add_argument("--last", type=int, default=None,
                    help="use only the last N pulses of each file for averaging")
    ap.add_argument("--window", type=parse_window, default=None,
                    help="explicit time window in ms, e.g. -1,3 (overrides --duration)")
    ap.add_argument("--duration", type=float, default=None,
                    help="plot this many ms after phase-1 onset; default full record")
    ap.add_argument("--pre", type=float, default=None,
                    help="show only this many ms of pre-stimulus baseline; default full pretrigger")
    ap.add_argument("--rsense", type=float,
                    help="override the current-sense resistance inferred from the BIN (ohm)")
    ap.add_argument("--out", type=str, default=None, help="output PNG path")
    ap.add_argument("--csv", action="store_true", help="also write mean/std CSV")
    ap.add_argument("--show", action="store_true", help="show interactive window")
    return ap


def main() -> int:
    ap = build_parser()
    args = ap.parse_args()

    if not args.files:
        here = Path(__file__).resolve().parent
        bins = sorted(here.glob("CIC*.BIN"))
        if bins:
            args.files = [str(bins[-1])]
        else:
            ap.error("no input file (pass a CICxxxx.BIN path)")

    try:
        import matplotlib
    except ImportError:
        print("matplotlib is required: pip install matplotlib", file=sys.stderr)
        return 2
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    files = []
    for f in args.files:
        cf = load_cic(f)
        mat = pulse_matrix(cf, args.vref, args.zero, args.pulse, args.last)
        print(describe(cf, mat, args.unit, args.vref, sense_resistance(cf, args.rsense)))
        files.append(cf)

    if len(files) == 1:
        out = plot_single(plt, files[0], args)
    else:
        out = plot_compare(plt, files, args)
    print(f"  saved {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
