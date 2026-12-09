# 评审意见处理方案（合入 firmware/main 前）

日期：2026-12-08
来源：队友 code review（6 项必改 + 3 项建议）
状态标注：**已核实**＝本地验证过；**成立**＝认同并要求修复；**存疑**＝与协议实践冲突，需先核对

---

## 一、必改项

### 1. Debug/Release 编译失败（CMake 依赖）— **已修复，待推送**

**核实**：`firmware/Users/tasks/chassis/CMakeLists.txt` 已补链接：

```cmake
target_link_libraries(zenith_chassis_task PUBLIC
        stm32cubemx zenith_motor zenith_chassis_cmd zenith_state zenith_algo
        zenith_cmd logging onepid
        zenith_island zenith_referee)          # 新增
```

并新建 `firmware/Users/modules/referee/CMakeLists.txt`（INTERFACE 库）、在
`Users/modules/CMakeLists.txt` 注册 `add_subdirectory(referee)`。
提交：`ef75afe`。

**剩余动作**
- 推送到 fork 的 `chassis` 分支（PR 会自动带上）。
- 双配置验证：
  ```
  cmake --preset Debug   && cmake --build --preset Debug
  cmake --preset Release && cmake --build --preset Release
  ```
  > 若仓库没有 `Release` preset，需先补 `CMakePresets.json` 条目。

---

### 2. `referee_ui.hpp` 三处问题

#### 2a. `uint64_t` 打包 96 位 — **成立，确认缺陷**

代码用 `std::uint64_t bits` 承载 96 位图形配置，`details_c/d/e` 左移 64/74/85 位属未定义行为，输出循环右移 64~88 位同样 UB → **后 4 字节不可靠**。

**改法**：改成 3 个 `std::uint32_t` 累加器，或最稳妥——**逐字段按字节写入**：

```cpp
// bit 游标从 0 开始，写 3/3/4/4/9/9/10/11/11/10/11/11 位，共 96 位
uint8_t out[12]{};
uint32_t bitpos = 0;
auto put = [&](uint32_t v, uint32_t w) {
    for (uint32_t i = 0; i < w; ++i, ++bitpos)
        if ((v >> i) & 1u) out[bitpos >> 3] |= uint8_t(1u << (bitpos & 7u));
};
```

#### 2b. `data_length = len + 2` — **存疑，需核对协议原文**

裁判系统帧头 `data_length` 在历史版本中**包含 cmd_id**（即 `payload + 2`），与评审意见相反。

**动作**
- 用已提取文本核对：`D:\conestm32\HELLO\tools\rm2027-protocol.txt`（搜索「帧头」「data_length」「数据段长度」）。
- 若原文明确“只算 data 段”，则改为 `len`。
- 若无法确认：**实测判定**——两种各烧一版，客户端能画出 `Y` 的那种即正确。

#### 2c. 1 kHz 任务里阻塞发送 — **成立**

`HAL_UART_Transmit(&huart1, ...)` 每帧 53 B @115200 ≈ **4.6 ms 阻塞**，放在 `chassis_task` 里会吃掉 5 个 1 kHz 周期。

**改法（二选一）**
- **首选**：改 `HAL_UART_Transmit_DMA` + `HAL_UART_TxCpltCallback` 完成标志，帧缓冲静态化。
- 备选：把 UI 发送移到独立的低频任务（10 Hz），`chassis_task` 只准备数据。

同时加发送节流：`0x0301` 上限 30 Hz，实际按 **10 Hz**。

---

### 3. `vt_remote.cpp` 靠 `memcmp` 判帧型 — **成立**

**问题**
1. 自定义控制器（`0x0302`）载荷静止时，与上一帧相同 → 被当作重复帧 → 计入 VT03 → 误判在线。
2. VT03 关机后，若 `0x0304` 仍在发静态包，会把 VT03 重新拉成在线并回放旧指令，**绕过断控保护**。

**改法**
- 给三类包各自维护「接收计数 + 最后时间戳」，在 `RPL::Parser` 的 `on_packet_received` 里**按类型回调**区分（RPL 支持分类型监听），彻底不用 `memcmp`。
- 在线判定：
  - VT03：`now - last_vt03_ms < timeout`（**只由 VT03 帧刷新**）
  - CustomController：独立超时
  - RemoteControl：独立超时
- 删除文件末尾 `#if 0` 备用解析块（已被评审要求清理）。

---

### 4. `measureDt()` 单位错 10⁶ 倍 — **已核实，成立**

现状（`chassis_task.cpp:53`）：

```cpp
const float dt = static_cast<float>(delta) / (static_cast<float>(SystemCoreClock) * 1.0e-6f);
```

`delta / (550e6 * 1e-6)` = `delta / 550` → **微秒**，不是秒（1 μs 周期会算成 1000 s）。

**改法**

```cpp
const float dt = static_cast<float>(delta) / static_cast<float>(SystemCoreClock);
```

并复核超限钳位：正常范围应为 `[1e-5, 5e-3]` s；修正后需要重新确认兜底 `kPeriodS` 不会被误触发。

**影响**：修正后 `dt_s` 才真正等于 1 ms，速度环积分、位置环、里程计、SPIN 位移**全部变准**。之前 `dt_s` 恒为兜底值 `kPeriodS`，所以行为“碰巧正确”，但测量本身是错的。

---

### 5. FreeRTOS 栈/堆与 `.ioc` 同步 — **成立**

**问题**：直接手改了 `Core/Src/freertos.c` 的非 `USER CODE` 区（重复 `#include "logging.h"`、栈大小、判空日志），CubeMX 重生成会覆盖。

**改法**
1. 把以下改动迁到 `zenith_firmware.ioc`（CubeMX GUI）：
   - 各任务 `Stack Size`（remoteTask **12 KB**、chassisTask 4 KB 等）
   - FreeRTOS `TOTAL_HEAP_SIZE`：**45 KB → 100 KB**
2. `#include "logging.h"` 移到 `/* USER CODE BEGIN Includes */` 区。
3. 判空日志改为 `USER CODE` 区，或封装成独立函数在 USER 段调用。
4. `vApplicationStackOverflowHook` **不要调 `log_err()`**（栈已溢出，格式化会二次 HardFault）：
   ```cpp
   void vApplicationStackOverflowHook(TaskHandle_t t, char* name) {
       (void)t; (void)name;
       taskDISABLE_INTERRUPTS();
       for (;;) { }        // 或直接 NVIC_SystemReset()
   }
   ```
5. 内存预算：10 个任务 ≈ 39 KB / 45 KB，**扩到 100 KB 后需重新评估**（H723 共 564 KB，AXI 512 KB 可放堆）。
6. 按 `firmware/README.md` 重跑 `fix_linker_memory.py`，保留自定义 `.ld`。

---

### 6. 编码问题 — **已核实，成立**

**BOM（实测 6/6 文件带 BOM）**

```
firmware/CMakeLists.txt                    BOM=True
firmware/Core/Inc/FreeRTOSConfig.h         BOM=True
firmware/Core/Src/freertos.c               BOM=True
firmware/Users/tasks/buzzer/buzzer_task.cpp BOM=True
firmware/Users/algo/YawCompensator.hpp     BOM=True
firmware/Users/modules/ws2812/ws2812.hpp   BOM=True
```

**改法**：统一以「UTF-8 无 BOM」写回

```powershell
$enc = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText($path, $text, $enc)
```

（`Set-Content -Encoding utf8` 在本机 PowerShell 会写 BOM，必须换掉。）

**ws2812 中文乱码**：从 HEAD 恢复原文件
```powershell
git checkout HEAD -- firmware/Users/modules/ws2812/ws2812.hpp firmware/Users/modules/ws2812/ws2812.cpp
```
（若确有功能改动，需逐行比对后手工重应用。）

---

## 二、优化建议

### 7. 急停/故障联动登岛 — 采纳

`estop`、`FAULT_SAFE`、离开 S 档等 `continue` 分支需在跳转前调用：

```cpp
island::stopAll();
island::poll(dt_s);   // 保证 CAN3 立刻发出一帧零电流
```

否则登岛电机保持上一次电流，属于**安全隐患**。

### 8. 去掉 `kBusProbe` 对机械臂总线的初始化 — 采纳

`chassis_task.cpp` 里 `probe_can1` / `initBus(&hfdcan1)` 会抢占机械臂总线，联调前必须移除（保留 `probe_can3` 可选）。

### 9. `zenith_vofa_task` 默认开关 — 需产品确认

`firmware/CMakeLists.txt` 的 `zenith_vofa_task` 是否默认常开，待定；建议改为可选 target。

### 10. 拆分大文件 — 采纳（后续迭代）

- `chassis_task.cpp`（1300+ 行）→
  `chassis_fault.cpp`（故障检测）/ `chassis_mode.cpp`（模式机）/ `chassis_hold.cpp`（位置保持）
- `shell_task.cpp` → 底盘专属命令抽到 `chassis_shell_cmd.cpp`
- 后续 PR 按模块拆小 commit

---

## 三、提交切分计划

| # | 提交 | 内容 | 依赖 |
|---|---|---|---|
| 1 | `fix: unblock Debug/Release build (CMake deps)` | 已在 `ef75afe`，仅需推送 | — |
| 2 | `fix(referee-ui): pack 96-bit figure config without UB` | 2a | — |
| 3 | `fix(referee-ui): send via DMA instead of blocking UART` | 2c | 2 |
| 4 | `fix(remote): track packet types without memcmp` | 3 | — |
| 5 | `fix(chassis): measureDt returns seconds, not microseconds` | 4 | — |
| 6 | `chore(freertos): move stack/heap config into .ioc` | 5 | — |
| 7 | `chore: strip BOM and restore ws2812 comments` | 6 | — |
| 8 | `fix(island): stop wheels on estop/fault/gear-leave` | 7 | — |
| 9 | `chore(chassis): drop hfdcan1 probe` | 8 | — |
| 10 | `refactor(chassis): split task into fault/mode/hold files` | 10 | 后续 PR |

---

## 四、验收清单

```
[ ] 干净目录 cmake --preset Debug   && build 通过
[ ] 干净目录 cmake --preset Release && build 通过
[ ] 无 BOM：6 个文件全部复查
[ ] ws2812 中文显示正常（git diff 无乱码）
[ ] measureDt 实测 dt_s ≈ 0.001 s（可加一次性日志校验）
[ ] referee_ui 单帧长度 = 5 + 2 + 51 + 2 = 60 字节（按 2b 结论调整）
[ ] 客户端能看到自检字符 "Y"
[ ] 拔 VT03 电源 → 400 ms 内报掉线（0x0304 静态包不得拉回在线）
[ ] 急停时登岛电机立即零电流
[ ] 烧录整车版验证四轮正常
```

---

## 五、优先级建议

```
P0（阻塞合并）：2a 打包 UB、4 measureDt、1 CMake（已修待推）
P1（安全/正确性）：2c 阻塞发送、3 memcmp 判型、7 急停联动登岛
P2（工程规范）：5 .ioc 同步、6 BOM/乱码、8 去掉 hfdcan1 探针
P3（重构）：9 vofa 开关、10 拆文件
```
