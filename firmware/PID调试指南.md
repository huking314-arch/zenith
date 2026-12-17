# Zenith 固件 — PID 与参数调试指南

> 本文档针对实际调试场景，从「改什么」「怎么改」「改成什么」三个维度展开。

---

## 一、底盘速度环 PID 调优

### 现状诊断

当前默认参数：
```cpp
Kp = 1.60f,  Ki = 0.20f,  Kd = 0.00f,
MaxOutput = 10.0 A,  IntegralLimit = 5.0 A
```

### 常见问题

| 现象 | 原因 | 解决方案 |
|------|------|---------|
| 轮子响应慢、加速不快 | Kp 过低 | 增大 Kp（建议 1.6 → 2.0）|
| 轮子抖动/超调 | Kp 过高 | 减小 Kp，增大 Kd（Kd 从 0 → 0.02）|
| 目标为 0 时停不住、蠕动 | Ki 过大或未清积分 | 确保 `kResetIntegralOnZeroTarget = true`，降低 Ki |
| 转弯偏向一侧 | 四轮参数不一致 | 用 Shell `speed_pid` 单轮调节 |
| 功率限制器触发时电流突跳 | 钳位切换过快 | 增大 MaxOutput、调整积分限幅 |

### 调试步骤

#### Step 1：确认基础工作点

在 VOFA+ 中观察单轮反馈：
- 目标速度：5 rad/s
- 实际速度：是否在 1~2 s 内稳定？
- 电流纹波：±0.5 A 以内为正常。

#### Step 2：增大 Kp（快速响应）

```bash
# Shell 命令实时测试（无需重编）
speed_pid 0 2.0 0.20 0.00    # 轮 0 (右前)
speed_pid 1 2.0 0.20 0.00    # 轮 1 (左前)
speed_pid 2 2.0 0.20 0.00    # 轮 2 (左后)
speed_pid 3 2.0 0.20 0.00    # 轮 3 (右后)
```

观察响应：从 0 → 10 rad/s 目标应在 100~200 ms 内到位。

#### Step 3：增大 Kd（抑制超调）

如果响应超调（速度冲过目标后又回拉）：
```bash
speed_pid 0 2.0 0.20 0.02    # 加入 Kd = 0.02
```

观察超调量。如果超调 < 5%，参数稳定。

#### Step 4：降低 Ki（防积分饱和）

如果发现停止时有蠕动（目标 0 但还在转），确认：
1. `kResetIntegralOnZeroTarget = true`（默认已启用）
2. 降低 Ki：`Ki = 0.15f`（从 0.20 → 0.15）

#### Step 5：确认并写入代码

满意后改 `chassis_def.hpp` 第 188~192 行，重编。

### 推荐参数组

#### 情景 1：标准比赛（平衡响应 + 稳定性）
```cpp
constexpr float kSpeedKp = 1.80f;
constexpr float kSpeedKi = 0.18f;
constexpr float kSpeedKd = 0.01f;
```

#### 情景 2：快速反应（优先加速，可接受微抖）
```cpp
constexpr float kSpeedKp = 2.20f;
constexpr float kSpeedKi = 0.15f;
constexpr float kSpeedKd = 0.03f;
```

#### 情景 3：稳定保守（温度/功耗敏感）
```cpp
constexpr float kSpeedKp = 1.40f;
constexpr float kSpeedKi = 0.20f;
constexpr float kSpeedKd = 0.00f;
```

---

## 二、功率限制器模型标定

### 背景

电机功率 = 扭矩 × 转速 + 铜损 + 铁损 + 其他。  
C620 ESC 内部不完全准确，MCU 侧用更精确的模型补偿。

### 参数位置

**文件：`Users/modules/power/power.hpp`**

```cpp
struct MotorPowerModelParams {
    float ktorquerpm{1.99688994e-6f};  // 扭矩功率系数
    float ki2{8.9401e-9f};             // 铜损（I²）系数
    float kw2{1.5511e-7f};             // 铁损（ω²）系数
    float cidlew{0.0f};                // 空载偏置
    // 高功率段参数（>80 W 混合）
    float highki2{8.9401e-9f};
    float highkw2{7.8924e-7f};
    float highcidlew{0.0f};
    float segmentthresholdw{80.0f};    // 切换点
    float segmentblendwidthw{20.0f};   // 平滑宽度
};
```

### 何时需要重标定

- 换了新 ESC（型号不同）
- 齿轮比改了
- 电机型号改了（从 M3508 → 其他）

### 标定方法（简易）

**工具：示波器 + 功率表 / 安培表**

1. **台架固定一个轮子**，施加恒定电流（如 5 A）。
2. **记录转速** ω_rpm（从 C620 反馈）。
3. **测量实际功率** P_actual（电压表 × 安培表）。
4. **代入模型**，调整系数使 P_model ≈ P_actual。

通常已经标定好，**不建议自己改**，除非明确功率限制器失效。

---

## 三、超电档位与功率目标

### 核心概念

```
P_target（底盘速度环的输入）
    ↓
功率限制器（按当前转速缩放电流）
    ↓
4 轮总电流 ≤ 50 W（硬上限）
```

### 三个功率参数

| 参数 | 文件 | 含义 | 典型值 |
|------|------|------|-------|
| `kTeamChassisLimitW` | `chassis_def.hpp` L75 | 硬上限（不可超） | 50 W |
| `g_boost_w` | `supercap.cpp` L49 | 加速档额外功率 | 30 W |
| `kDefaultRefereeLimitW` | `supercap_safety.cpp` L9 | 裁判离线保守值 | 50 W |

### 工作流程

#### 情景 1：常规档（无 boost）
```
DATA[2]（裁判上限）= 50 W
  ↓
P_target = 50 W（基准）
  ↓
功率限制器以 50 W 为目标缩放电流
  ↓
实际电流：4 轮 ≤ 50 W
```

#### 情景 2：加速档（boost ON）
```
暂停键按下 → supercap::setBoostEnabled(true)
  ↓
P_target = 50 W（基准）+ effectiveBoostW()
  → effectiveBoostW() 取决于超电能量 & 缓冲能量
  ↓
如果能量 ≥ 15%：P_target = 50 + 30 = 80 W
如果能量  5~15%：P_target = 50 + (线性插值)（逐步降低）
如果能量 ≤  5%：P_target = 50 W（boost 失效，只有基准）
```

### 修改 boost 量

**方法 1：代码改 + 重编**

```cpp
// supercap.cpp L49
std::atomic<float> g_boost_w{40.0f};   // 从 30 改到 40 W
```

**方法 2：Shell 在线改（无需重编）**

```bash
cap_boost 40    # 设置加速档为 40 W
cap_boost ?     # 查询当前值
```

### 调整建议

| 场景 | boost 推荐值 | 理由 |
|------|-------------|------|
| 保守（温度/器件敏感） | 20 W | 50+20=70W，偏稳定 |
| 标准比赛 | 30 W | 50+30=80W，均衡 |
| 激进（需要快速加速） | 40 W | 50+40=90W，但需确认超电容量和散热 |

---

## 四、战术状态机与能量管理

### 状态优先级

```
FaultSafe（故障保护）
    ↓ 仅当无故障时
CapOffline（超电掉线）
    ↓ 仅当超电在线时
RefereeOffline（裁判离线）
    ↓ 仅当裁判在线时
LowEnergy（能量低）
    ↓ 仅当能量充足时
Climb（登岛）
    ↓ 仅当无登岛时
Boost（加速档）
    ↓ 仅当无加速档时
Normal（正常）
```

### 核心参数

**文件：`Users/modules/chassis/tactical_state.hpp` L40~44**

```cpp
constexpr uint8_t  kEnergyEnterPct   = 15;   // 能量 ≤15% 进入 LowEnergy
constexpr uint8_t  kEnergyExitPct    = 20;   // 能量 ≥20% 退出 LowEnergy
constexpr uint16_t kBufferEnterJ     = 30;   // 缓冲 ≤30 J 进入低缓冲
constexpr uint16_t kBufferExitJ      = 40;   // 缓冲 ≥40 J 退出低缓冲
constexpr uint32_t kRefereeOfflineMs = 1200; // 裁判 >1.2s 无帧判掉线
```

### 能量控制逻辑

**文件：`Users/modules/supercap/supercap_safety.cpp`**

```cpp
// 超电能量 5~15% 区间：线性插值 boost 有效量
if (input.energy_pct >= 15) {
    effective_boost = boost;  // 15% 以上全额
} else {
    ratio = (pct - 5) / (15 - 5);  // 5~15% 线性
    effective_boost = boost * clamp(ratio, 0, 1);
}

// 缓冲能量 < 30 J：整体功率打 0.8 折
if (buffer_energy_j < 30) {
    target_w *= 0.80f;  // P_target 降低 20%
}
```

### 调整能量阈值的场景

#### 情景 1：超电容量小（需要更保守）
```cpp
// 改低进入阈值，早点保护
constexpr uint8_t kEnergyEnterPct = 20;  // 从 15 → 20
constexpr uint8_t kEnergyExitPct  = 25;  // 从 20 → 25
```

#### 情景 2：超电容量大（可以更激进）
```cpp
// 改高进入阈值，多用电容能量
constexpr uint8_t kEnergyEnterPct = 10;
constexpr uint8_t kEnergyExitPct  = 15;
```

---

## 五、小陀螺参数调优

### 波形类型与选择

**文件：`Users/modules/chassis/chassis_def.hpp` L85~97**

| 波形 | 代码值 | 特点 | 适用场景 |
|------|-------|------|---------|
| constant | 0 | 恒定自转，无起伏 | 对手瞄准能力强，需稳定转速 |
| sine | 1 | 正弦摆动，会过零（短暂停转） | 进攻突发，吸引瞄准 |
| bias | 2 | 在基础速率上下起伏，不过零 | 均衡，推荐 |
| fusion | 3 | 多谐波合成，更复杂的运动 | 高级技术，调试复杂 |

### 参数速查

```cpp
constexpr float kSpinRateRadS       = 4.5f;  // 基础转速
constexpr float kSpinMinRadS        = 2.0f;  // 平移打满时的最低转速
constexpr float kSpinRateSlewRadS2  = 20.0f; // 加速限制（防突跳）
constexpr float kSpinSineAmpRadS    = 1.0f;  // 波形幅值
constexpr float kSpinSineFreqHz     = 0.5f;  // 波形频率
```

### 常见问题

| 问题 | 原因 | 方案 |
|------|------|------|
| 小陀螺太快，转不起来 | kSpinRateRadS 过高 + 轮速预算不足 | 降低 kSpinRateRadS（4.5 → 3.5）|
| 转速卡顿、不均匀 | 功率限制器波动 / 波形参数不合适 | 检查功率限制器，改用 bias 波形 |
| 波形变化太剧烈 | 幅值过大或频率过高 | 降低 kSpinSineAmpRadS / kSpinSineFreqHz |
| 平移时转速掉得太多 | kSpinMinRadS 过高 | 降低 kSpinMinRadS（2.0 → 1.5）|

### 在线调试（无需重编）

```bash
# Shell 命令
spin_set 1          # 切换波形：1=sine
spin_rate 3.5       # 设置基础转速
spin_amp 0.8        # 设置幅值
spin_freq 0.3       # 设置频率
```

---

## 六、航向补偿（yaw compensation）

### 原理

麦克纳姆轮直行/横移时受力不对称 → 车体缓慢偏航。  
用 IMU yaw 锁定目标方向 → 偏航误差 × Kp → 补偿角速度。

### 参数

**文件：`Users/modules/chassis/chassis_def.hpp` L153~159**

```cpp
constexpr float kYawKp = 2.0f;         // 偏航角偏差 → 补偿角速度
constexpr float kYawKd = 0.05f;        // 陀螺 z 阻尼
constexpr float kYawMaxComp = 1.5f;    // 补偿角速度上限
constexpr float kYawCmdDeadband = 0.15f; // 主动转向死区
```

### 启用步骤

1. **确认 IMU 方向**（VOFA+ 中观察欧拉角）：
   - 车体逆时针转 → yaw 增大？
   - 若相反，改 `kYawSign = -1.0f`

2. **启用补偿**：
   ```bash
   yaw_on     # 或在 S 档下自动启用
   ```

3. **观察偏航校正**：在 VOFA+ 看 `yaw_error`，应逐渐趋向 0。

### 参数微调

| 现象 | 调整 |
|------|------|
| 校正太慢 | 增大 Kp（2.0 → 3.0）|
| 校正过度、振荡 | 减小 Kp，增大 Kd |
| 主动转向时无法精确转向 | 减小 kYawCmdDeadband（0.15 → 0.10）|

---

## 七、位置保持（Position Hold）

### 工作流程

1. 操作者在 S 档松开摇杆。
2. 底盘停稳 250 ms（`kPosHoldSettleMs`）后，里程计锁定当前位置为参考点。
3. 若车体漂移超过 20 mm（`kPosHoldEngageM`），自动回位。
4. 回到 8 mm 以内（`kPosHoldStopM`）时停止，避免振荡。

### 参数

**文件：`Users/modules/chassis/chassis_def.hpp` L163~173**

```cpp
constexpr bool  kPosHoldDefaultOn  = true;
constexpr std::uint32_t kPosHoldSettleMs = 250;  // 停稳时间
constexpr float kPosHoldKpXY       = 1.6f;       // 位移误差 → 回位速度
constexpr float kPosHoldMaxMps     = 0.20f;      // 回位速度上限
constexpr float kPosHoldDeadMps    = 0.005f;     // 输出死区
constexpr float kPosHoldEngageM    = 0.020f;     // 触发回位的漂移阈值
constexpr float kPosHoldStopM      = 0.008f;     // 停止回位的精度
constexpr float kPosHoldGiveUpM    = 1.5f;       // 漂移太大时放弃回位
```

### 常见问题

| 现象 | 原因 | 方案 |
|------|------|------|
| 松杆后不回位 | 里程计漂移未超 20 mm | 检查里程计精度，或改低 `kPosHoldEngageM` |
| 回位速度太慢 | Kp 过低 | 增大 Kp（1.6 → 2.0）|
| 回位在目标周围振荡 | 回差（stop 点）太大 | 改低 `kPosHoldStopM`（0.008 → 0.005）|
| 底盘漂移太多就放弃 | `kPosHoldGiveUpM` 过小 | 改高（1.5 → 2.0 m）|

---

## 八、故障检测与保护

### 参数

**文件：`Users/modules/chassis/chassis_def.hpp` L100~113**

```cpp
constexpr uint32_t kFaultGraceMs      = 1200;  // 上电宽限期（ms）
constexpr uint32_t kOfflineTimeoutMs   = 150;  // 电机掉线判定（ms）
constexpr float    kMaxTemperatureC    = 70.0f; // 温度上限（°C）
constexpr uint32_t kRecoverStableMs    = 400;  // 恢复防抖（ms）
constexpr uint32_t kAlarmPeriodMs      = 1000; // 报警节流（ms）
```

### 故障流程

```
电机掉线 OR 温度 > 70°C
    ↓
立即进入 FAULT_SAFE（所有轮卸力）
    ↓
故障排除后，必须连续健康 400 ms 才恢复
    ↓
回到 Normal
```

### 调整建议

#### 情景 1：台架调试（单个电机）
```cpp
constexpr bool kOnlyMonitorSeenWheels = true;  // 只检测上过线的轮子
```

#### 情景 2：实车全场（严格模式）
```cpp
constexpr bool kOnlyMonitorSeenWheels = false; // 任何掉线都立刻报警
```

---

## 九、实战调试检查清单

### 上电前

- [ ] 检查 `kWheelDirection[]` 中各轮是否正确（+1 或 -1）
- [ ] 确认 `kTeamChassisLimitW` 与本队规则一致（通常 50 W）
- [ ] 机械臂任务是否需要启用（若启用，检查 FDCAN1 总线）

### 上电后

- [ ] 遥控试信号，确认各轮转向正确（前进 → 4 轮都向前）
- [ ] 位置保持是否有效（松杆后停稳）
- [ ] 小陀螺是否能进入（拨轮中位 + 触发键）
- [ ] VOFA+ 显示功率是否合理（无指令时 0 W，满速 ~45 W）
- [ ] 超电状态是否在线（VOFA+ 显示能量百分比）

### 功率限制器验证

```bash
# Shell 命令：单轮全电流输出（不走功率限制器）
motor 0 10.0    # 轮 0 输出 10 A
# 观察 VOFA+ 功率显示
# 预期：4 轮都断电时，只有轮 0 有电流，总功率 ≈ 电流² × 电阻 / 功率系数
```

### 能量转换验证

```bash
# Shell 命令
cap_boost 30       # 设置 boost 为 30 W
cap_set 1 50       # 超电使能，DATA[2]=50 W
# 观察 VOFA+ PowerLimitState
# p_target 应为 50 W（boost 被能量门限禁用 OR 能量足够时 80 W）
```

---

## 十、Shell 命令快速参考

| 命令 | 功能 | 示例 |
|------|------|------|
| `speed_pid <wheel> <kp> <ki> <kd>` | 设置单轮速度 PID | `speed_pid 0 2.0 0.2 0.01` |
| `current_pid <wheel> <kp> <ki> <kd>` | 设置单轮电流 PID | `current_pid 0 0.5 0 0` |
| `speed_limits <wheel> <integral> <max_out>` | 速度环限幅 | `speed_limits 0 5.0 10.0` |
| `motor <wheel> <current_a>` | 直接输出电流（不走功率限制） | `motor 0 5.0` |
| `bmotor <wheel> <speed_rad_s>` | 目标轮速（走功率限制） | `bmotor 0 10.0` |
| `yaw_on` / `yaw_off` | 启用/禁用航向补偿 | `yaw_on` |
| `spin_set <wave>` | 切换小陀螺波形（0/1/2/3） | `spin_set 2` |
| `spin_rate <rad_s>` | 设置基础转速 | `spin_rate 3.5` |
| `cap_boost <w>` | 设置加速档功率 | `cap_boost 40` |
| `cap_set <enable> <limit_w>` | 超电使能 + 功率限制 | `cap_set 1 50` |
| `resume` | 清除急停 | `resume` |
| `estop` | 触发急停 | `estop` |

---

## 十一、常见参数组合方案

### 方案 A：保守稳定（推荐新手）

```cpp
// chassis_def.hpp
constexpr float kSpeedKp = 1.4f;
constexpr float kSpeedKi = 0.2f;
constexpr float kSpeedKd = 0.0f;
constexpr float kRemoteMaxLinearMps = 1.0f;
constexpr std::uint8_t kTeamChassisLimitW = 50;

// supercap.cpp
std::atomic<float> g_boost_w{20.0f};  // 保守 boost

// tactical_state.hpp
constexpr uint8_t kEnergyEnterPct = 20;
```

**特点**：响应稳定，误报少，电机温度低。

---

### 方案 B：均衡竞争（推荐标赛）

```cpp
// chassis_def.hpp
constexpr float kSpeedKp = 1.8f;
constexpr float kSpeedKi = 0.18f;
constexpr float kSpeedKd = 0.01f;
constexpr float kRemoteMaxLinearMps = 1.4f;
constexpr std::uint8_t kTeamChassisLimitW = 50;

// supercap.cpp
std::atomic<float> g_boost_w{30.0f};

// tactical_state.hpp
constexpr uint8_t kEnergyEnterPct = 15;
```

**特点**：加速快，能量利用充分。

---

### 方案 C：激进快速（推荐进攻）

```cpp
// chassis_def.hpp
constexpr float kSpeedKp = 2.2f;
constexpr float kSpeedKi = 0.15f;
constexpr float kSpeedKd = 0.03f;
constexpr float kRemoteMaxLinearMps = 1.4f;
constexpr std::uint8_t kTeamChassisLimitW = 50;

// supercap.cpp
std::atomic<float> g_boost_w{40.0f};

// tactical_state.hpp
constexpr uint8_t kEnergyEnterPct = 10;
```

**特点**：响应快，转向敏锐，但可能出现轮子抖动。需良好的散热。

---

## 总结

**改参数的顺序（推荐）：**

1. **验证基础** → 轮子转向、里程计精度
2. **调速度 PID** → 从 Kp 开始，再加 Kd
3. **调功率目标** → boost 量、能量阈值
4. **调小陀螺** → 转速、波形、平移预算
5. **调航向补偿** → Kp/Kd 微调（可选）
6. **验证一体化** → 在实际赛场环境测试

