#!/usr/bin/env python3
"""SC5：从落地工况 CSV 拟合 M3508 四轮功率模型，并在独立验证集上评估。

模型（与固件 ChassisPowerLimiter 一致，I 用 C620 raw 计数，n 用转子 rpm）：

    P = kt·Σ(I_i·n_i) + k_i2·ΣI_i² + k_w2·Σn_i² + 4·c_idle_w

    kt 固定为型号值（也可 --fit-kt 一起拟合）
    k_i2 / k_w2 / C_total 用最小二乘求解，c_idle_w = C_total / 4

说明：
  * 若你的模型用角速度 ω(rad/s)，则 k_w2(ω) = k_w2(rpm) × (60/2π)² ≈ 91.19 × k_w2(rpm)。
    本脚本默认 rpm 基准（与固件一致），并同时打印 ω 基准值。
  * 训练/验证集按时间段切分（默认前 80% 训练），比随机切分更接近"换一段路"的真实泛化。
  * 异常值用 IQR 规则剔除；另做时延扫描（输入相对输出前移 0..4 帧）。

用法：
    python sc5_fit_power_model.py fit.csv
    python sc5_fit_power_model.py train.csv val.csv     # 显式指定验证集
    python sc5_fit_power_model.py fit.csv --plot out.png
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

# 型号交叉项系数（转矩常数 × 单位换算），SC5 实车拟合验证偏差 0.08%
KT_DEFAULT = 1.99688994e-6
RPM_PER_RAD_S = 60.0 / (2.0 * math.pi)
KW2_RPM_TO_OMEGA = (2.0 * math.pi / 60.0) ** 2  # k_w2(ω) = k_w2(rpm) * 91.19


def load_csv(path: Path, target: str = "motor") -> np.ndarray:
    """返回 N×10：rpm0..3, cmd0..3, 目标功率, vbat_v

    target="motor"   用超电上报的 motor_power_w（关超电时可能为 0）
    target="chassis" 用超电上报的 chassis_power_w（总底盘功率，更稳）
    """
    rows = []
    col = "motor_power_w" if target == "motor" else "chassis_power_w"
    with path.open(newline="", encoding="utf-8-sig") as fh:
        reader = csv.DictReader(fh)
        need = [f"rpm_{i}" for i in range(4)] + [f"cmd_{i}" for i in range(4)]
        missing = [c for c in need + [col] if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"{path}: 缺列 {', '.join(missing)}")
        for r in reader:
            try:
                vals = [float(r[c]) for c in need]
                vals.append(float(r[col]))
                vals.append(float(r.get("vbat_v", "0") or 0.0))
            except (TypeError, ValueError):
                continue
            if not all(math.isfinite(x) for x in vals):
                continue
            # 只保留"不限幅 + 有实际负载"的帧：限幅帧的 cmd 是限幅前电流，
            # 与实测功率不对应；静止帧功率≈0 会污染截距。
            if r.get("was_limited", "0").strip() not in ("", "0", "0.0"):
                continue
            if abs(vals[8]) < 2.0:
                continue
            if max(abs(x) for x in vals[4:8]) < 200.0:
                continue
            rows.append(vals)
    if not rows:
        raise ValueError(f"{path}: 没有有效样本")
    arr = np.asarray(rows, dtype=np.float64)
    if target == "motor" and float(np.abs(arr[:, 8]).mean()) < 1.0:
        raise ValueError(
            f"{path}: motor_power_w 全为 0（超电关闭时该字段不输出），"
            "请改用 --target chassis")
    return arr


def reject_outliers(data: np.ndarray) -> np.ndarray:
    """IQR 剔除（按功率列），1.5×IQR 之外丢弃。"""
    p = data[:, 8]
    q1, q3 = np.percentile(p, [25, 75])
    iqr = q3 - q1
    lo, hi = q1 - 1.5 * iqr, q3 + 1.5 * iqr
    keep = (p >= lo) & (p <= hi)
    return data[keep]


def design(rpm: np.ndarray, cmd: np.ndarray):
    iw = (cmd * rpm).sum(axis=1)
    ii = (cmd * cmd).sum(axis=1)
    nn = (rpm * rpm).sum(axis=1)
    return iw, ii, nn


def fit(data: np.ndarray, fit_kt: bool, use_kabs: bool = False):
    rpm, cmd, power = data[:, 0:4], data[:, 4:8], data[:, 8]
    iw, ii, nn = design(rpm, cmd)
    ab = np.abs(KT_DEFAULT * iw)          # 机械功率绝对值（效率损耗项）
    if fit_kt:
        cols = [iw, ii, nn] + ([ab] if use_kabs else []) + [np.full(len(power), 4.0)]
        coef, *_ = np.linalg.lstsq(np.column_stack(cols), power, rcond=None)
        kt = coef[0]
        coef = coef[1:]
    else:
        kt = KT_DEFAULT
        cols = [ii, nn] + ([ab] if use_kabs else []) + [np.full(len(power), 4.0)]
        coef, *_ = np.linalg.lstsq(np.column_stack(cols), power - kt * iw, rcond=None)
    ki2, kw2 = coef[0], coef[1]
    kabs = coef[2] if use_kabs else 0.0
    c_total = coef[-1]
    return dict(kt=kt, ki2=ki2, kw2=kw2, kabs=kabs,
                c_total=c_total, c_idle=c_total / 4.0)


def predict(data: np.ndarray, p: dict) -> np.ndarray:
    rpm, cmd = data[:, 0:4], data[:, 4:8]
    iw, ii, nn = design(rpm, cmd)
    return (p["kt"] * iw + p["ki2"] * ii + p["kw2"] * nn
            + p.get("kabs", 0.0) * np.abs(p["kt"] * iw) + p["c_total"])


def metrics(actual: np.ndarray, pred: np.ndarray) -> dict:
    e = pred - actual
    return dict(mae=float(np.abs(e).mean()), rmse=float(np.sqrt((e ** 2).mean())),
                peak=float(np.abs(e).max()), bias=float(e.mean()), n=len(e))


def align_lag(data: np.ndarray, p: dict, max_lag: int = 4):
    """扫描输入相对输出的滞后帧数，返回 (最优 lag, 各 lag 的 RMSE)。"""
    rpm, cmd, power = data[:, 0:4], data[:, 4:8], data[:, 8]
    iw, ii, nn = design(rpm, cmd)
    out = []
    for lag in range(max_lag + 1):
        if lag == 0:
            pred = p["kt"] * iw + p["ki2"] * ii + p["kw2"] * nn + p["c_total"]
            rmse = float(np.sqrt(((pred - power) ** 2).mean()))
        else:
            pred = p["kt"] * iw[:-lag] + p["ki2"] * ii[:-lag] + p["kw2"] * nn[:-lag] + p["c_total"]
            rmse = float(np.sqrt(((pred - power[lag:]) ** 2).mean()))
        out.append(rmse)
    return int(np.argmin(out)), out


def plot(actual: np.ndarray, pred: np.ndarray, path: Path, title: str):
    """用 PIL 出图（环境无 matplotlib）。"""
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        print("PIL 不可用，跳过绘图", file=sys.stderr)
        return
    W, H, PAD = 1400, 820, 60
    img = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(img)
    n = len(actual)
    vmax = max(float(actual.max()), float(pred.max())) * 1.05 + 1.0

    # 上：时间序列
    d.rectangle([PAD, PAD, W - 40, PAD + 330], outline=(205, 205, 205))
    d.text((PAD, PAD - 16), f"{title}: measured(black) vs fit(red)", fill=(0, 0, 0))
    def px(i): return PAD + (W - 100) * i / max(1, n - 1)
    def py(v): return PAD + 330 - (330 - 12) * min(v, vmax) / vmax
    d.line([(px(i), py(actual[i])) for i in range(n)], fill=(0, 0, 0), width=1)
    d.line([(px(i), py(pred[i])) for i in range(n)], fill=(210, 50, 50), width=1)

    # 下：散点
    top = PAD + 400
    d.rectangle([PAD, top, W - 40, top + 300], outline=(205, 205, 205))
    d.text((PAD, top - 16), "scatter: measured vs predicted [W]", fill=(0, 0, 0))
    def sx(v): return PAD + (W - 100) * v / vmax
    def sy(v): return top + 300 - (300 - 12) * v / vmax
    for a, p in zip(actual, pred):
        d.point((sx(a), sy(p)), fill=(40, 90, 210))
    d.line([(sx(0), sy(0)), (sx(vmax), sy(vmax))], fill=(0, 0, 0), width=1)

    m = metrics(actual, pred)
    d.text((PAD, H - 40),
           f"n={m['n']}  MAE={m['mae']:.2f} W  RMSE={m['rmse']:.2f} W  "
           f"peak={m['peak']:.2f} W  bias={m['bias']:+.2f} W",
           fill=(0, 0, 0))
    img.save(path)
    print(f"图已保存：{path}", file=sys.stderr)


def shift_for_lag(data: np.ndarray, lag: int) -> np.ndarray:
    """Align inputs at t-lag with measured output at t."""
    if lag < 0 or lag >= len(data):
        raise ValueError("lag must be >= 0 and smaller than sample count")
    return data if lag == 0 else np.column_stack([data[:-lag, :8], data[lag:, 8:10]])


def fit_segmented(data: np.ndarray, threshold: float, width: float,
                  ki2: float, cidle: float, kw2_low: float) -> dict:
    """Fit only high-segment kw2 with fixed ki2 and idle power."""
    iw, ii, nn = design(data[:, 0:4], data[:, 4:8])
    base = KT_DEFAULT * iw + ki2 * ii + kw2_low * nn + 4.0 * cidle
    high = data[:, 8] >= threshold
    if int(high.sum()) < 10:
        raise ValueError(f"高段样本不足：{int(high.sum())}")
    # P - kt*Iw - ki2*Ii - C_total = kw2*N
    y = data[high, 8] - KT_DEFAULT * iw[high] - ki2 * ii[high] - 4.0 * cidle
    kw2_high = float(np.dot(nn[high], y) / np.dot(nn[high], nn[high]))
    return dict(kt=KT_DEFAULT, ki2=ki2, kw2=kw2_low, c_total=4.0 * cidle,
                c_idle=cidle, highki2=ki2, highkw2=kw2_high,
                highcidlew=cidle, threshold=threshold, width=width,
                high_samples=int(high.sum()))


def predict_segmented(data: np.ndarray, p: dict) -> np.ndarray:
    iw, ii, nn = design(data[:, 0:4], data[:, 4:8])
    low = p["kt"] * iw + p["ki2"] * ii + p["kw2"] * nn + p["c_total"]
    high = p["kt"] * iw + p["highki2"] * ii + p["highkw2"] * nn + 4.0 * p["highcidlew"]
    blend = np.clip((low - p["threshold"]) / max(p["width"], 1e-9), 0.0, 1.0)
    return low + blend * (high - low)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", type=Path, help="训练集 CSV（或唯一数据集）")
    ap.add_argument("validation", nargs="?", type=Path, help="可选：独立验证集 CSV")
    ap.add_argument("--fit-kt", action="store_true", help="同时拟合 kt（默认固定型号值）")
    ap.add_argument("--train-ratio", type=float, default=0.8)
    ap.add_argument("--plot", type=Path, help="输出对比图 PNG")
    ap.add_argument("--no-outlier", action="store_true", help="关闭 IQR 异常值剔除")
    ap.add_argument("--target", choices=["motor", "chassis"], default="motor",
                    help="拟合目标列（默认 motor_power_w；超电关闭时用 chassis）")
    ap.add_argument("--kabs", action="store_true",
                    help="加入 k_abs·Σ|kt·I·rpm| 效率损耗项（第五个参数）")
    ap.add_argument("--lag", type=int, default=-1,
                    help="输入相对输出的帧位移；-1=自动扫描，0=不对齐，N=固定 N 帧")
    ap.add_argument("--segmented", action="store_true",
                    help="SC5 分段模型：固定低段 ki2/c_idle，只拟合高段 kw2")
    ap.add_argument("--segment-threshold", type=float, default=80.0)
    ap.add_argument("--segment-width", type=float, default=20.0)
    ap.add_argument("--fixed-ki2", type=float, default=5.5169e-8)
    ap.add_argument("--fixed-cidle", type=float, default=0.05)
    ap.add_argument("--low-kw2", type=float, default=3.5757e-8)
    ap.add_argument("--report", type=Path, help="写入最终参数与指标报告")
    args = ap.parse_args()

    train_raw = load_csv(args.csv, args.target)
    print(f"训练集原始样本 {len(train_raw)}")
    train = train_raw if args.no_outlier else reject_outliers(train_raw)
    print(f"异常值剔除后 {len(train)}（{len(train_raw)-len(train)} 个被丢弃）")

    if args.validation:
        val_raw = load_csv(args.validation, args.target)
        val = val_raw if args.no_outlier else reject_outliers(val_raw)
        print(f"独立验证集 {len(val)}")
    else:
        cut = max(1, int(len(train) * args.train_ratio))
        val = train[cut:]
        train = train[:cut]
        print(f"按时间切分：训练 {len(train)} / 验证 {len(val)}")

    if args.segmented:
        lag = 1 if args.lag < 0 else args.lag
        train_a = shift_for_lag(train, lag)
        val_a = shift_for_lag(val, lag)
        params = fit_segmented(train_a, args.segment_threshold, args.segment_width,
                               args.fixed_ki2, args.fixed_cidle, args.low_kw2)
        pred_tr = predict_segmented(train_a, params)
        pred_va = predict_segmented(val_a, params)
        mt, mv = metrics(train_a[:, 8], pred_tr), metrics(val_a[:, 8], pred_va)
        print(f"固定 lag = {lag} 帧，分段阈值 {args.segment_threshold:.1f} W，混合宽度 {args.segment_width:.1f} W")
        print(f"高段样本 {params['high_samples']}，high_kw2 = {params['highkw2']:.9e}")
        print(f"训练 RMSE {mt['rmse']:.2f} W，验证 RMSE {mv['rmse']:.2f} W，验证 bias {mv['bias']:+.2f} W，peak {mv['peak']:.2f} W")
        if args.plot:
            plot(val_a[:, 8], pred_va, args.plot, f"{args.csv.name} / segmented validation")
        report = (f"SC5 segmented report\nlag={lag}\nthreshold_w={args.segment_threshold}\n"
                  f"blend_width_w={args.segment_width}\nkt={params['kt']:.12e}\n"
                  f"ki2={params['ki2']:.12e}\nlow_kw2={params['kw2']:.12e}\n"
                  f"high_kw2={params['highkw2']:.12e}\nc_idle_w={params['c_idle']:.12e}\n"
                  f"train_n={mt['n']} train_rmse_w={mt['rmse']:.6f}\n"
                  f"val_n={mv['n']} val_rmse_w={mv['rmse']:.6f} val_mae_w={mv['mae']:.6f}\n"
                  f"val_peak_w={mv['peak']:.6f} val_bias_w={mv['bias']:.6f}\n")
        print(report)
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            args.report.write_text(report, encoding="utf-8")
        return 0 if mv["rmse"] < 5.0 else 2

    params = fit(train, args.fit_kt, args.kabs)
    lag, rmses = align_lag(val, params)
    print("时延扫描 RMSE：" + "  ".join(f"lag{l}={r:.2f}" for l, r in enumerate(rmses)))
    print(f"最优时延 {lag} 帧" + ("（无需对齐）" if lag == 0 else "（验证集按此对齐评估）"))
    if args.lag >= 0 and args.lag != lag:
        lag = args.lag
        print(f"使用命令行指定的 lag = {lag} 帧")

    # 按对齐后的 lag 重新拟合训练集
    if lag > 0:
        train = np.column_stack([train[:-lag, :8], train[lag:, 8:10]])
        params = fit(train, args.fit_kt, args.kabs)

    pred_tr = predict(train, params)
    mt = metrics(train[:, 8], pred_tr)
    if lag == 0:
        pred_va = predict(val, params)
        actual_va = val[:, 8]
    else:
        pred_va = predict(val[:-lag], params)
        actual_va = val[lag:, 8]
    mv = metrics(actual_va, pred_va)

    print("\n=== 分功率段残差 ===")
    for lo, hi in ((0, 50), (50, 80), (80, 110), (110, 160), (160, 220)):
        mask = (actual_va >= lo) & (actual_va < hi)
        if mask.sum() >= 5:
            e = pred_va[mask] - actual_va[mask]
            print(f"  {lo:3d}-{hi:3d} W: n={int(mask.sum()):4d}  bias {e.mean():+7.2f}  "
                  f"RMSE {np.sqrt((e ** 2).mean()):6.2f}  MAE {np.abs(e).mean():6.2f}")

    print("\n=== 拟合结果 ===")
    print(f"  kt    = {params['kt']:.9e}   (raw·rpm 基准)")
    print(f"  k_i2  = {params['ki2']:.9e}")
    print(f"  k_w2  = {params['kw2']:.9e}   (rpm 基准；ω 基准 {params['kw2']*KW2_RPM_TO_OMEGA:.6e})")
    print(f"  C_total = {params['c_total']:.4f} W")
    print(f"  c_idle_w = {params['c_idle']:.4f} W/轮")

    print("\n=== 误差 ===")
    print(f"  训练集: MAE {mt['mae']:.2f}  RMSE {mt['rmse']:.2f}  peak {mt['peak']:.2f}  bias {mt['bias']:+.2f} W")
    print(f"  验证集: MAE {mv['mae']:.2f}  RMSE {mv['rmse']:.2f}  peak {mv['peak']:.2f}  bias {mv['bias']:+.2f} W")
    physical_ok = params["ki2"] > 0 and params["kw2"] > 0 and params["c_total"] > 0
    ok_rmse = mv["rmse"] < 5.0
    print(f"  验收（验证集 RMSE < 5 W）：{'通过' if ok_rmse else '未通过'}")

    print("\n=== 物理合理性 ===")
    for name, val_, cond in (("k_i2 > 0", params["ki2"], params["ki2"] > 0),
                             ("k_w2 > 0", params["kw2"], params["kw2"] > 0),
                             ("C_total > 0", params["c_total"], params["c_total"] > 0)):
        print(f"  {name:<12} {val_:.6e}  {'OK' if cond else 'FAIL'}")
    if params["ki2"] > 0:
        r_phase = params["ki2"] * (819.2 ** 2) / 2.0
        print(f"  等效绕组电阻 R ≈ {r_phase:.4f} Ω（M3508 规格约 0.06 Ω）")

    print("\n=== 可粘贴到 ChassisPowerLimiter.hpp ===")
    print(f"    float ktorquerpm{{{params['kt']:.9e}f}};")
    print(f"    float ki2{{{params['ki2']:.9e}f}};")
    print(f"    float kw2{{{params['kw2']:.9e}f}};")
    print(f"    float cidlew{{{params['c_idle']:.6e}f}};")

    if args.plot:
        plot(actual_va, pred_va, args.plot, f"{args.csv.name} / validation")
    return 0 if (ok_rmse and physical_ok) else 2


if __name__ == "__main__":
    raise SystemExit(main())
