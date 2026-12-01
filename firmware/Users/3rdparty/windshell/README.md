# WindShell

WindShell 是面向嵌入式与串口场景的 header-only C++20 命令行库。命令表可放在静态存储区，参数包装器由模板生成；运行时只做线性命令查找和原地解析。Shell 使用固定容量缓冲区，库本身不申请堆内存。

## 特性

- 通过 `make_command<handler>()` 静态绑定函数，无 `std::function`
- 使用 `std::string_view` 零拷贝传递字符串参数
- 支持整数、浮点数、布尔值和 `std::string_view`
- 可通过 `argument_parser<T>` 扩展枚举或业务类型解析
- 支持逐字节或成块输入、行编辑、历史记录及常见终端编辑键
- 可单独使用 `CommandExecutor`，不引入终端编辑与历史存储
- 单头聚合入口，也可按需包含细分头文件

## 快速上手

```cpp
#include <windshell.hpp>

void uart_write(std::string_view text) { /* 发送 text */ }
void set_led(int pin, bool enabled) { /* 控制硬件 */ }

constexpr windshell::Command commands[] = {
    windshell::make_command<set_led>("led", "led <pin> <on|off>")
};

int main()
{
    windshell::Shell shell(commands, uart_write);
    shell.feed("led 13 on\r\n");
}
```

实际设备通常从 UART/DMA 接收字节，再在主循环或任务中调用 `feed()`。输出回调和命令处理器会被同步调用。

## 集成与安装

作为源码子目录使用：

```cmake
add_subdirectory(path/to/windshell)
target_link_libraries(firmware PRIVATE windshell::windshell)
```

也可以安装后通过 CMake package 使用：

```bash
cmake -S . -B build -DBUILD_TESTING=OFF
cmake --install build --prefix /opt/windshell
```

```cmake
find_package(windshell CONFIG REQUIRED)
target_link_libraries(firmware PRIVATE windshell::windshell)
```

若安装到自定义目录，配置 consumer 时传入 `-DCMAKE_PREFIX_PATH=/opt/windshell`。

## 构建与测试

```bash
cmake -S . -B build -DBUILD_TESTING=ON -DBUILD_WS_EXAMPLE=ON
cmake --build build
ctest --test-dir build --output-on-failure
./build/examples/wind_shell_example
./build/examples/wind_shell_example --demo
```

第一个命令进入持续交互式 shell（推荐），第二个为演示模式（打印一次性脚本输出，适合快速了解行为）。测试使用 GoogleTest；系统未安装时，首次配置会下载 1.17.0。旧的 `BUILD_WS_TEST=ON` 仍可使用，但已由标准选项 `BUILD_TESTING` 取代。项目要求支持 C++20 的编译器。

## 输入与参数规则

命令名和参数以 ASCII 空格或 tab 分隔；当前不支持引号、反斜杠转义或包含空白的单个参数。布尔值接受 `1/0`、`true/false`、`on/off`（小写）。`\r`、`\n` 或 `\r\n` 提交一行。过长的行和过多的参数会被拒绝，不会执行截断后的命令。

交互编辑支持退格、Delete、左右方向键、Home/End，以及用上下方向键浏览历史。`Ctrl-A`/`Ctrl-E` 分别移动到行首/行尾，`Ctrl-U` 清空当前行，`Ctrl-C` 取消当前行；`Ctrl-P`/`Ctrl-N` 与上/下方向键的历史导航行为一致。终端发送的参数化 CSI 序列也受支持：`ESC[nC`/`ESC[nD` 可向右/左移动 `n` 个字符，`ESC[nA`/`ESC[nB` 可跨 `n` 条历史记录；省略 `n` 或令 `n=0` 时按 1 处理，超过范围时停在行或历史边界，不循环。

可运行 `./build/examples/wind_shell_example` 手动验证：先依次提交 `led 13 on`、`add 7 2.5`，再输入一段未提交的命令；按两次上/下方向键或 `Ctrl-P`/`Ctrl-N` 检查历史与草稿恢复。输入 `ledx 13 on` 后用左方向键移动到 `x`、按 Delete 并提交，可验证行中编辑。需要直接测试参数化序列时，可让终端或串口测试程序发送 `\x1B[3D`、`\x1B[2C`、`\x1B[2A` 和 `\x1B[2B`。

传给处理器的 `std::string_view` 指向 Shell 的行缓冲区，只保证在该次处理器调用期间有效。需要长期保存时，请在处理器内复制数据。

自定义类型通过特化解析器接入；解析函数必须消费并校验整个 token，失败时返回 `std::nullopt`：

```cpp
template <>
struct windshell::argument_parser<Mode>
{
    static std::optional<Mode> parse(std::string_view text);
};
```

默认行长、token 数和历史深度分别为 128、16 和 8。建议用类型配置每个实例；历史深度设为 0 可完全移除历史存储：

```cpp
using SmallConfig = windshell::ShellConfig<64, 8, 0>;
using SmallShell = windshell::BasicShell<SmallConfig>;
SmallShell shell(commands, uart_write);
```

兼容宏 `WINDSHELL_MAX_LINE_LENGTH`、`WINDSHELL_MAX_TOKENS` 和 `WINDSHELL_HISTORY_SIZE` 只影响默认别名 `windshell::Shell`；使用宏时，同一程序的所有翻译单元必须保持一致。

## 嵌入式与 DMA 注意事项

`Shell::feed()` 会进行编辑、解析、输出并可能执行用户处理器，因此不要直接在 ISR 中调用，除非整个调用链都满足中断时延与线程安全要求。更常见的做法是在 ISR 中只记录接收进度，在任务或主循环中消费。需要将 UART/RTOS 实例传给输出函数时，可使用接受 `void*` 上下文和 `ContextPrintCallback` 的构造函数，避免全局适配器。

使用 `DmaRingBuffer` 时，调用方仍需负责 DMA 缓存一致性、内存屏障以及防止消费期间写入区域变化。仅传 NDTR 的 `sync_and_feed()` 无法区分“无新数据”和 DMA 恰好写满一圈；能维护从 0 开始的单调生产字节计数时，应使用 `sync_and_feed_total()`，并检查返回的 `DmaSyncStatus` 与丢弃字节数。计数器与缓冲区必须一起重置。一个 Shell/DMA 缓冲区应由单一消费上下文驱动；这些类型不提供内部锁。
