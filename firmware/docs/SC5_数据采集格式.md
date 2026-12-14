# SC5 数据采集格式

建议使用 UTF-8 CSV，每行一个样本。必须在整车落地、带完整自重的工况进行。

固件以 100 Hz（`vofa_task.cpp` 的 `kPeriodMs = 10`）发送 23 通道 JustFloat 帧，96 B/帧，
在 UART10（115200 8N1）上约占 83% 带宽；经无线 DAP 桥接后实测 36~100 Hz，帧间隔有抖动，
因此时间轴一律以 ch19 `t_ms` 为准，不要用帧号推算。

## VOFA+ 通道映射（23 通道，JustFloat）

| ch | 字段 | 单位 | 说明 |
|----|------|------|------|
| 0–3 | `cmd_0`..`cmd_3` | C620 raw | 进入限幅器前的原始电流（模型输入 I） |
| 4–7 | `rpm_0`..`rpm_3` | 转子 rpm | 由 `speed_rad_s × 减速比 × (60/2π)` 换算 |
| 8 | `p_pred_initial_w` | W | 限幅前四轮预测总功率 |
| 9 | `p_pred_limited_w` | W | 限幅后预测总功率 |
| 10 | `p_target_w` | W | MCU 侧功率目标（slew 后） |
| 11 | `chassis_power_w` | W | 超电实测底盘功率 |
| 12 | `motor_power_w` | W | 超电实测电机功率（**拟合目标列**） |
| 13 | `vbat_v` | V | 母线电压 |
| 14 | `scale_factor` | — | 本周期缩放系数（1.0 = 未限幅） |
| 15 | `was_limited` | 0/1 | 本周期是否触发限幅 |
| 16 | `energy_pct` | 0–100 | 超电能量百分比 |
| 17 | `p_ref_w` | W | DATA[2] 裁判功率上限 |
| 18 | `boost_eff_w` | W | 本周期实际生效加速量 |
| 19 | `t_ms` | ms | HAL_GetTick() 时间戳（CSV 时间对齐用） |
| 20 | `p_meas_lpf_w` | W | LPF 滤波后的裁判实测底盘功率 |
| 21 | `outer_correction_w` | W | 外环 PI 修正量（OFF 时 = 0） |
| 22 | `p_eff_w` | W | 外环输出功率目标（OFF 时 = `p_target_w`） |

## CSV 列顺序

`tools/vofa_bin2csv.py` 从 `.bin` 直接生成这个表头，无需手工重命名：

```text
t_ms,
rpm_0,rpm_1,rpm_2,rpm_3,
cmd_0,cmd_1,cmd_2,cmd_3,
motor_power_w,vbat_v,chassis_power_w,
p_pred_initial_w,p_pred_limited_w,p_target_w,
energy_pct,was_limited
```

> ch20~22（`p_meas_lpf_w`、`outer_correction_w`、`p_eff_w`）只用于在线诊断与
> `outer_stat` 对照，不写入 CSV，也不参与拟合。
>
> `cmd_i` 使用 C620 原始电流单位，`rpm_i` 使用转子 rpm。
> 训练集和验证集应按**动作片段**分开（不同路段或不同时段），不能只随机打散同一段数据。

## 验收判据

在独立验证集上，模型预测功率与超电实测 `motor_power_w` 的误差须满足：

- **验证集 RMSE < 5 W**（稳态 / 中等动态工况）
- `k_i2 > 0`、`k_w2 > 0`、`C_total > 0`（物理合理性）
- 等效绕组电阻 `R = k_i2 × 819.2² / 2` 应在 0.04–0.10 Ω 范围内（M3508 规格 ~0.06 Ω）

拟合脚本 `tools/sc5_fit_power_model.py` 自动完成上述全部检查，并以退出码 2 标记验收未通过。

## 拟合脚本用法

```bash
# 单文件（前 80% 训练 / 后 20% 验证）
python tools/sc5_fit_power_model.py fit.csv

# 显式独立验证集
python tools/sc5_fit_power_model.py train.csv val.csv

# 生成对比图
python tools/sc5_fit_power_model.py fit.csv --plot result.png

# 超电关闭时用裁判实测列
python tools/sc5_fit_power_model.py fit.csv --target chassis
```

脚本输出参数可直接粘贴到 `ChassisPowerLimiter.hpp` 的 `MotorPowerModelParams` 结构体。
