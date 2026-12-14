# SC5 数据采集格式

建议使用 UTF-8 CSV，每行一个样本。采集频率为 100～200 Hz，必须在整车落地、带完整自重的工况进行。

```text
t_ms,rpm_0,rpm_1,rpm_2,rpm_3,cmd_0,cmd_1,cmd_2,cmd_3,motor_power_w,vbat_v,p_pred_initial_w,p_pred_limited_w,p_target_w,energy_pct
```

`cmd_i` 使用 C620 原始电流单位，`rpm_i` 使用转子 rpm。训练集和验证集应按动作片段分开，不能只随机打散同一段数据。

拟合脚本为 `tools/sc5_fit_power_model.py`。脚本固定使用源模型的交叉项系数，拟合 `k_i2`、`k_w2` 和四轮总静态功耗 `C_total`，输出单轮 `c_idle_w = C_total / 4`，并检查验证集 RMSE 与峰值误差。
