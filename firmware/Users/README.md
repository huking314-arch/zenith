# Users 层约定：分三层，tasks 可直接调 modules 与 bsp

本目录（`firmware/Users/`）的代码只分三层，**依赖只能向下，不能向上**：

```
tasks/     业务循环：调度、时序、模式切换、发布状态
   │  ├──────────────┐
   ▼                  ▼
modules/             bsp（板级封装，见下）
   │
   ▼
CubeMX 生成的 Core/（外设初始化、中断入口）
```

## 允许的调用

| 调用方 | 可以调用 | 说明 |
|---|---|---|
| `tasks/*` | **modules/** 的任何公开函数 | 直接调，不需要再加一层转发 |
| `tasks/*` | **bsp** 封装（`fdcan.h`、`usart.h`、`main.h`、`tim.h` 等 CubeMX 句柄，`cmsis_os2.h`、`HAL_GetTick`） | 直接用，例如 `osDelayUntil`、`HAL_GetTick()` |
| `tasks/*` | `state/`、`cmd/`、`algo/`、`utility/` | 状态发布、命令队列、纯算法、基础组件 |
| `modules/*` | CubeMX 句柄与外设 HAL、`utility/`、`3rdparty/` | 模块自带硬件细节 |
| `modules/*` | `state/` | ⚠ 尽量避免。状态应由 task 写；现有 `remote/vt_remote.cpp` 是历史遗留 |

## 禁止

1. **modules → tasks**：模块不得 include 任何 `*_task.hpp`，也不得调用 task 里的函数。
2. **task → task**：两个任务之间只通过 `state::`（单向数据）和 `cmd::`（命令队列）通信，不得互相 include。
3. **跨总线抢占**：一条 CAN 总线只能由一个 task 负责 `initBus` + `flushBus`（底盘 `hfdcan2`、机械臂 `hfdcan1`）。
4. **在 1 kHz 控制环里调 `log_inf`**：它是阻塞 DMA，一行 6–8 ms。

## 新增模块的标准动作（三步，缺一不可）

```cmake
# 1) Users/modules/<name>/CMakeLists.txt
add_library(zenith_<name> <name>.cpp)
target_include_directories(zenith_<name> PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_<name> PUBLIC stm32cubemx)
```

```cmake
# 2) Users/modules/CMakeLists.txt
add_subdirectory(<name>)
```

```cmake
# 3) 调用它的 task 库
target_link_libraries(zenith_<x>_task PUBLIC ... zenith_<name>)
```

## 文件与命名

- 只允许 **`.hpp` / `.cpp`**（不新增 `.h` / `.c`；CubeMX 生成物除外）。
- 头文件：`#ifndef INC_4PI_<NAME>_HPP` 保护；C 链接入口用 `extern "C"`。
- 类型 `PascalCase`、函数 `camelCase`、成员 `m_` 前缀、文件 `snake_case`、命名空间小写。
- 代码注释英文，文档中文。
- 单位：`rad`、`rad/s`（输出轴）、`A`、`N·m`、`s`、`ms`、`m`。

## 实现要求

- 模块内部辅助函数放匿名命名空间，不暴露到头文件。
- 跨任务数据结构的字段随手加注释；`state::` 的结构必须保持 **trivially copyable**（`SeqBuf` 有 `static_assert`）。
- 修改 `.ioc` 后必须：保留 `STM32H723XG_FLASH.ld`、保留启动汇编的 `.itcm_text` 拷贝、跑 `fix_linker_memory.py`。
