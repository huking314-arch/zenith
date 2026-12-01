#ifndef WINDSHELL_EXECUTOR_HPP
#define WINDSHELL_EXECUTOR_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "command.hpp"
#include "config.hpp"

namespace windshell
{
    enum class DispatchStatus : uint8_t
    {
        empty,
        success,
        command_not_found,
        invalid_arguments,
        too_many_tokens,
        invalid_handler
    };

    struct DispatchResult
    {
        DispatchStatus status;
        const Command* command;

        [[nodiscard]] constexpr explicit operator bool() const
        {
            return status == DispatchStatus::success;
        }
    };

    /**
     * Allocation-free command parser and dispatcher without terminal editing.
     * String-view arguments remain valid only for the duration of execute().
     */
    template <size_t MaxTokens = default_max_tokens>
    class CommandExecutor
    {
        static_assert(MaxTokens > 0, "WindShell token count must be greater than zero");

    public:
        constexpr explicit CommandExecutor(const std::span<const Command> commands)
            : m_commands(commands)
        {
        }

        [[nodiscard]] DispatchResult execute(const std::string_view line) const
        {
            std::array<std::string_view, MaxTokens> tokens{};
            size_t token_count = 0;
            size_t start = 0;

            while (true)
            {
                start = line.find_first_not_of(" \t", start);
                if (start == std::string_view::npos)
                {
                    break;
                }
                if (token_count == tokens.size())
                {
                    return {DispatchStatus::too_many_tokens, nullptr};
                }

                const size_t end = line.find_first_of(" \t", start);
                tokens[token_count++] = line.substr(start, end - start);
                if (end == std::string_view::npos)
                {
                    break;
                }
                start = end;
            }

            if (token_count == 0)
            {
                return {DispatchStatus::empty, nullptr};
            }

            const std::string_view command_name = tokens[0];
            const std::span args(tokens.data() + 1, token_count - 1);
            for (const Command& command : m_commands)
            {
                if (command.name != command_name)
                {
                    continue;
                }
                if (command.handler == nullptr)
                {
                    return {DispatchStatus::invalid_handler, &command};
                }
                if (!command.handler(args))
                {
                    return {DispatchStatus::invalid_arguments, &command};
                }
                return {DispatchStatus::success, &command};
            }

            return {DispatchStatus::command_not_found, nullptr};
        }

        [[nodiscard]] constexpr std::span<const Command> commands() const
        {
            return m_commands;
        }

    private:
        std::span<const Command> m_commands;
    };
} // namespace windshell

#endif // WINDSHELL_EXECUTOR_HPP
