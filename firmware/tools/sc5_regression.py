#!/usr/bin/env python3
"""Replay SC5 with firmware defaults. Use --plot to refresh the validation chart."""
import json
import sys
from pathlib import Path

import numpy as np

import re

HEADER = (Path(__file__).resolve().parents[1] / "Users/algo/ChassisPowerLimiter.hpp").read_text(encoding="utf8")


def param(name):
    match = re.search(r"float\s+" + name + r"\{([0-9.eE+-]+)f?\}", HEADER)
    if not match:
        raise ValueError(name)
    return float(match[1])


def predict(d: np.ndarray, lag: int = 1, legacy=False) -> np.ndarray:
    """Return predictions on the measurement timeline."""
    if not 0 <= lag < len(d):
        raise ValueError("invalid lag")
    cap = param("maxrawcurrent")
    i = np.clip(d[:, :4], -cap, cap)
    r = d[:, 4:8]
    mech = param("ktorquerpm") * i * r
    low = mech + param("ki2") * i*i + param("kw2") * r*r + param("cidlew")
    high = mech + param("highki2") * i*i + param("highkw2") * r*r + param("highcidlew")
    x = (low if legacy else low.sum(axis=1, keepdims=True)) - param("segmentthresholdw")
    width = param("segmentblendwidthw")
    blend = np.clip(x / width, 0, 1) if width > 0 else (x >= 0)
    p = np.maximum(low + blend * (high - low), 0).sum(axis=1)
    return np.pad(p[:len(p)-lag], (lag, 0), constant_values=np.nan)


def runs(mask: np.ndarray):
    """连续 True 段长度分布，返回 (段数, 最长段帧数)。"""
    if not mask.any():
        return 0, 0
    idx = np.flatnonzero(mask)
    best = 1
    cur = 1
    for a, b in zip(idx, idx[1:]):
        if b == a + 1:
            cur += 1
            best = max(best, cur)
        else:
            cur = 1
    return 1 + int((np.diff(idx) > 1).sum()), best


def main() -> int:
    args = sys.argv[1:]
    lag = 1
    limit_w = 50.0
    if "--lag" in args:
        lag = int(args[args.index("--lag") + 1])
    if "--limit-w" in args:
        limit_w = float(args[args.index("--limit-w") + 1])

    manifest_path = Path(__file__).resolve().parent.parent / "docs" / "sc5_regression.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    out_dir = Path(manifest["out_dir"])

    print(f"lag={lag}  限值={limit_w:.0f} W  批次 {len(manifest['sets'])} 个")
    print(f"{'批次':<8}{'n':>6}{'RMSE1':>7}{'RMSE100':>8}{'MAE100':>8}{'Bias':>8}"
          f"{'>50帧':>7}{'最长段':>7}{'超限能量J':>10}")
    failures = []
    rows = []
    for s in manifest["sets"]:
        path = out_dir / s["file"]
        if not path.exists():
            print(f"{s['name']:<8}  缺文件: {path}")
            failures.append(f"{s['name']}: 缺文件")
            continue
        d = np.load(path)
        t = (d[:, 19] - d[0, 19]) / 1000.0
        cmd = d[:, 0:4]
        rpm = d[:, 4:8]
        motor = d[:, 12]
        chassis = d[:, 11]
        lim = d[:, 15]
        aI = np.abs(cmd).max(axis=1)
        aW = np.abs(rpm).max(axis=1)
        active = (aI > 200) & (aW > 100)
        over = (chassis > limit_w) & active
        p = predict(d, lag)
        old = predict(d, lag, legacy=True)
        moving = np.roll(active & (lim < 0.5), lag) & (motor > 2) & np.isfinite(p)
        e = p[moving] - motor[moving]
        rmse1 = np.sqrt(np.mean(e**2)) if e.size else np.nan
        # Do not splice disconnected stretches into one 100-frame window.
        k = np.ones(100) / 100
        valid = np.convolve(moving.astype(int), np.ones(100), "valid") == 100
        def smooth(v):
            return np.convolve(v, k, "valid")[valid]
        pe = smooth(p - motor)
        rmse = np.sqrt(np.mean(pe**2)) if pe.size else np.nan
        mae = np.mean(abs(pe)) if pe.size else np.nan
        bias = pe.mean() if pe.size else np.nan
        if not pe.size:
            failures.append(f"{s['name']}: no complete window")
        else:
            rows.append((s["name"], np.sqrt(np.mean(smooth(old-motor)**2)), rmse, len(pe)))
        print(f"  {s['name']} changed={np.sum(moving & (abs(p-old)>0.001))} windows={len(pe)}")
        n_over = int(over.sum())
        segs, longest = runs(over)
        energy = float(np.clip(chassis[over] - limit_w, 0, None).sum() * 0.01)  # ~10 ms/帧
        print(f"{s['name']:<8}{int(moving.sum()):>6}{rmse1:>7.2f}{rmse:>8.2f}{mae:>8.2f}"
              f"{bias:>+8.2f}{n_over:>7}{longest:>7}{energy:>10.1f}")
        if rmse > 5.0:
            failures.append(f"{s['name']}: RMSE100 {rmse:.2f} > 5 W")
        if longest > 100:  # > 1 s 持续超限算失败（SC6 判据）
            failures.append(f"{s['name']}: 持续超限 {longest} 帧")
    print()
    if "--plot" in args and rows:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 4.8), layout="constrained")
        labels, before, after, counts = zip(*rows)
        x = np.arange(len(rows))
        for offset, values, color, label in [(-.2, before, "#8096ad", "Per wheel"),
                                              (.2, after, "#00796b", "Shared total")]:
            bars = ax.bar(x + offset, values, .38, color=color, label=label)
            ax.bar_label(bars, fmt="%.2f", fontsize=8)
        ax.axhline(5, color="#bc503d", linestyle="--", label="5 W criterion")
        ax.set_xticks(x, [f"{n}\n({c})" for n,c in zip(labels, counts)])
        ax.set_ylabel("RMSE (W)")
        ax.set_xlabel("Dataset (complete 100-frame windows)")
        ax.set_title(f"SC5   |   Unrestricted commands vs I12   |   lag {lag} frame(s)")
        ax.set_ylim(0, max(5, max(before), max(after))*1.35)
        ax.legend(ncol=3, frameon=False)
        fig.savefig(manifest_path.parent / "figures/sc5_p2_replay.png", dpi=160)
    if failures:
        for f in failures:
            print(f"[FAIL] {f}")
        return 1
    print("[OK] 全部批次通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
