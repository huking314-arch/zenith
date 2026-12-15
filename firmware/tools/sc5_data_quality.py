#!/usr/bin/env python3
"""SC5 采集数据质量检查。

用法：
    python sc5_data_quality.py out/vofa_stress_c2.npy [更多 .npy]
    python sc5_data_quality.py out/vofa_stress_c2.npy --train out/sc5_v3.npy out/sc5_150b.npy

检查项：
  1. 帧数 / 时长 / 实际帧率
  2. t_ms 单调性与跳变间隔（>200 ms 视为断流）
  3. 重复帧（相邻两帧 t_ms 相同）
  4. 非有限值
  5. 运动帧的 rpm / 功率覆盖，并给出相对训练集的覆盖率
  6. 限幅帧占比

任一硬性检查失败时返回非 0。
"""
import sys
from pathlib import Path

import numpy as np


def load(path: Path) -> np.ndarray:
    if path.suffix == ".npy":
        return np.load(path)
    raise SystemExit(f"只支持 .npy：{path}")


def check(path: Path, train_rpm_max: float | None) -> int:
    d = load(path)
    t = d[:, 19]
    tsec = (t - t[0]) / 1000.0
    dt = np.diff(t)
    frames = len(d)
    span = float(tsec[-1]) if frames > 1 else 0.0
    rate = frames / span if span > 0 else 0.0

    problems = []
    if frames < 500:
        problems.append(f"帧数过少 ({frames})")
    if span <= 0:
        problems.append("时长为 0")
    if np.any(dt < 0):
        problems.append(f"t_ms 非单调: {int((dt < 0).sum())} 处倒退")
    dup = int((dt == 0).sum())
    if dup > frames * 0.02:
        problems.append(f"重复时间戳帧过多: {dup} ({100 * dup / max(1, frames - 1):.1f}%)")
    gaps = int((dt > 200).sum())
    if gaps > 5:
        problems.append(f"断流间隔 (>200 ms) {gaps} 处")
    bad = int((~np.isfinite(d)).sum())
    if bad:
        problems.append(f"非有限值 {bad} 个")

    cmd = d[:, 0:4]
    rpm = d[:, 4:8]
    motor = d[:, 12]
    lim = d[:, 15]
    en = d[:, 16]
    aI = np.abs(cmd).max(axis=1)
    aW = np.abs(rpm).max(axis=1)
    moving = (aI > 200) & (aW > 100)

    print(f"=== {path.name} ===")
    print(f"  帧 {frames}  时长 {span:.1f} s  帧率 {rate:.1f} Hz  "
          f"重复 {dup}  断流 {gaps}  非有限 {bad}")
    print(f"  运动帧 {int(moving.sum())}  rpm {aW[moving].max() if moving.any() else 0:.0f}  "
          f"motor {motor[moving].max() if moving.any() else 0:.0f} W  "
          f"限幅帧 {int((lim > 0.5).sum())}  能量 {en.min():.0f}..{en.max():.0f}%")

    if train_rpm_max is not None and moving.any():
        over = int((aW[moving] > train_rpm_max).sum())
        pct = 100.0 * over / int(moving.sum())
        print(f"  训练集 rpm 上限 {train_rpm_max:.0f}，超出帧 {over} ({pct:.1f}%)")
        if pct > 20.0:
            problems.append(f"rpm 覆盖率低: {pct:.1f}% 的运动帧超出训练转速")

    for p in problems:
        print(f"  [FAIL] {p}")
    if not problems:
        print("  [OK]")
    return 1 if problems else 0


def main() -> int:
    args = sys.argv[1:]
    train_max = None
    if "--train" in args:
        i = args.index("--train")
        train_files = [Path(x) for x in args[i + 1:]]
        args = args[:i]
        rmax = 0.0
        for p in train_files:
            d = np.load(p)
            aW = np.abs(d[:, 4:8]).max(axis=1)
            ok = aW > 100
            if ok.any():
                rmax = max(rmax, float(aW[ok].max()))
        train_max = rmax
        print(f"训练集 rpm 上限: {rmax:.0f}")
    rc = 0
    for a in args:
        rc |= check(Path(a), train_max)
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
