#!/usr/bin/env python3
"""SC5 离线回归验证：用固定的历史采集批次比较模型的误差分布。

用法：
    python sc5_regression.py
    python sc5_regression.py --lag 1 --limit-w 50

数据清单在 firmware/docs/sc5_regression.json（out/ 下的 .npy）。
只统计"车在动且未限幅"的帧（限幅帧的 cmd 是限幅前电流，不能用于模型评估）。

输出每个批次的 RMSE / MAE / Bias / P95 以及 chassis 超限统计，
并检查 SC6 的两个验收项：最大连续超限时间、累计超限能量。
"""
import json
import sys
from pathlib import Path

import numpy as np

# 当前固件的分段模型参数（与 ChassisPowerLimiter.hpp 保持一致）
KT = 1.99688994e-6
KI2 = 5.5169e-8
KW2_LOW = 3.5757e-8
KW2_HIGH = 6.421591e-7
CIDLE = 0.05
SEG_THRESHOLD = 80.0
SEG_BLEND = 20.0


def predict(d: np.ndarray, lag: int = 1) -> np.ndarray:
    """用当前固件参数重算四轮功率预测（分段 + 连续混合）。"""
    cmd = d[:, 0:4]
    rpm = d[:, 4:8]
    iw = (cmd * rpm).sum(axis=1)
    ii = (cmd * cmd).sum(axis=1)
    nn = (rpm * rpm).sum(axis=1)
    base = KT * iw + KI2 * ii + 4.0 * CIDLE
    p_low = base + KW2_LOW * nn
    p_high = base + KW2_HIGH * nn
    blend = np.clip((p_low - SEG_THRESHOLD) / SEG_BLEND, 0.0, 1.0)
    p = (1.0 - blend) * p_low + blend * p_high
    if lag > 0:
        p = np.concatenate([p[:-lag], np.full(lag, p[-1])])
    return p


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
        moving = (aI > 200) & (aW > 100) & (lim < 0.5) & (motor > 2)
        if moving.sum() < 100:
            print(f"{s['name']:<8}  跳过（运动帧 {int(moving.sum())}）")
            continue
        p = predict(d, lag)
        e = p[moving] - motor[moving]
        rmse1 = float(np.sqrt((e ** 2).mean()))
        # 验收口径：100 帧（约 1 s）滑动平均后再比较（SC5 文档定义）
        k = np.ones(100) / 100.0
        if len(e) > 100:
            pe = np.convolve(p[moving], k, "valid") - np.convolve(motor[moving], k, "valid")
        else:
            pe = e
        rmse = float(np.sqrt((pe ** 2).mean()))
        mae = float(np.abs(pe).mean())
        bias = float(pe.mean())
        over = (chassis > limit_w) & moving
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
    if failures:
        for f in failures:
            print(f"[FAIL] {f}")
        return 1
    print("[OK] 全部批次通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
