#ifndef WINDSHELL_CONFIG_HPP
#define WINDSHELL_CONFIG_HPP

#include <cstddef>
#include <string_view>

namespace windshell
{
    // 默认的行缓冲区大小，适用于大多数串口命令
#ifndef WINDSHELL_MAX_LINE_LENGTH
    inline constexpr size_t default_max_line_length = 128;
#else
    inline constexpr size_t default_max_line_length = WINDSHELL_MAX_LINE_LENGTH;
#endif

    // 默认的最大参数个数（包含命令名本身）
#ifndef WINDSHELL_MAX_TOKENS
    inline constexpr size_t default_max_tokens = 16;
#else
    inline constexpr size_t default_max_tokens = WINDSHELL_MAX_TOKENS;
#endif

    // 历史记录容量
#ifndef WINDSHELL_HISTORY_SIZE
    inline constexpr size_t default_history_size = 8;
#else
    inline constexpr size_t default_history_size = WINDSHELL_HISTORY_SIZE;
#endif

    /**
     * Compile-time resource and presentation settings for BasicShell.
     *
     * Prefer an explicit configuration type when different shell instances
     * need different limits. The legacy WINDSHELL_* definitions configure
     * only DefaultShellConfig and must be consistent across translation units.
     */
    template <size_t MaxLineLength = default_max_line_length,
              size_t MaxTokens = default_max_tokens,
              size_t HistorySize = default_history_size>
    struct ShellConfig
    {
        static_assert(MaxLineLength > 0, "WindShell line length must be greater than zero");
        static_assert(MaxTokens > 0, "WindShell token count must be greater than zero");

        static constexpr size_t max_line_length = MaxLineLength;
        static constexpr size_t max_tokens = MaxTokens;
        static constexpr size_t history_size = HistorySize;
        static constexpr std::string_view prompt = "windshell> ";
    };

    using DefaultShellConfig = ShellConfig<>;
} // namespace windshell

#endif //WINDSHELL_CONFIG_HPP
