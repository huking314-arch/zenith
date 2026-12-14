#!/usr/bin/env python3
"""把 VOFA JustFloat 原始采集（.bin）转成 SC5 拟合用的 CSV。

自动识别 19 通道（旧）、20 通道（带 t_ms）与 23 通道（SC5 完整诊断）帧格式。

用法：
    python vofa_bin2csv.py out/vofa_fit.bin            # 生成同名 .csv
    python vofa_bin2csv.py a.bin b.bin -o merged.csv   # 合并多份

输出列：
    t_ms, rpm_0..3, cmd_0..3, motor_power_w, vbat_v,
    chassis_power_w, p_pred_initial_w, p_pred_limited_w, p_target_w,
    energy_pct, was_limited

注意：SC5 帧间隔由设备 100 Hz 定时器决定，经无线 DAP 桥后应接近 100 Hz，
因此 t_ms 只能来自固件的 t_ms 通道；旧格式（19 通道）没有时间戳，
只能用帧号推算，脚本会在 stderr 提示。
"""
import argparse
import struct
import sys
from pathlib import Path

TAIL = b"\x00\x00\x80\x7f"
NOMINAL_HZ = 100.0

COLS_19 = (["cmd_raw0", "cmd_raw1", "cmd_raw2", "cmd_raw3"]
           + ["rpm0", "rpm1", "rpm2", "rpm3"]
           + ["P_pred_init", "P_pred_lim", "P_target", "chassis_power",
              "motor_power", "vbat", "scale", "was_limited", "energy_pct",
              "p_ref_w", "boost_eff_w"])


def load_frames(path: Path):
    raw = path.read_bytes()
    idx, s = [], 0
    while True:
        i = raw.find(TAIL, s)
        if i < 0:
            break
        idx.append(i)
        s = i + 4
    frames = []
    bad = 0
    for a, b in zip(idx, idx[1:]):
        payload = raw[a + 4:b]
        if len(payload) % 4 != 0:
            bad += 1
            continue
        n = len(payload) // 4
        if n not in (19, 20, 23):
            bad += 1
            continue
        vals = struct.unpack(f"<{n}f", payload)
        frames.append(vals)
    return frames, bad


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+", type=Path)
    ap.add_argument("-o", "--output", type=Path)
    args = ap.parse_args()

    rows, has_ts, bad_total = [], False, 0
    for path in args.inputs:
        frames, bad = load_frames(path)
        bad_total += bad
        print(f"{path.name}: {len(frames)} 帧, 异常 {bad} 帧", file=sys.stderr)
        if not frames:
            continue
        if len(frames[0]) in (20, 23):
            has_ts = True
        rows.extend(frames)

    if not rows:
        print("没有可用帧", file=sys.stderr)
        return 1

    out = args.output or args.inputs[0].with_suffix(".csv")
    with out.open("w", encoding="utf-8", newline="") as fh:
        header = ["t_ms", "rpm_0", "rpm_1", "rpm_2", "rpm_3",
                  "cmd_0", "cmd_1", "cmd_2", "cmd_3",
                  "motor_power_w", "vbat_v", "chassis_power_w",
                  "p_pred_initial_w", "p_pred_limited_w", "p_target_w",
                  "energy_pct", "was_limited"]
        fh.write(",".join(header) + "\n")
        t0 = None
        for i, v in enumerate(rows):
            if has_ts and len(v) in (20, 23):
                t_ms = v[19] if len(v) == 23 else v[19]
                if t0 is None:
                    t0 = t_ms
                t_rel = t_ms - t0
            else:
                t_rel = i * 1000.0 / NOMINAL_HZ
            rpm = v[4:8]
            cmd = v[0:4]
            motor = v[12]
            vbat = v[13]
            chassis = v[11]
            pred_i = v[8]
            pred_l = v[9]
            ptarget = v[10]
            energy = v[16]
            limited = 1 if v[15] > 0.5 else 0
            fields = [
                "%.1f" % t_rel,
                *["%.0f" % x for x in rpm],
                *["%.0f" % x for x in cmd],
                "%.1f" % motor,
                "%.3f" % vbat,
                "%.1f" % chassis,
                "%.1f" % pred_i,
                "%.1f" % pred_l,
                "%.1f" % ptarget,
                "%.1f" % energy,
                "%d" % limited,
            ]
            fh.write(",".join(fields) + "\n")

    if not has_ts:
        print("警告：旧格式无 t_ms 通道，时间轴按 %.0f Hz 推算" % NOMINAL_HZ,
              file=sys.stderr)
    print(f"写入 {out}（{len(rows)} 行，异常帧 {bad_total}）", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
