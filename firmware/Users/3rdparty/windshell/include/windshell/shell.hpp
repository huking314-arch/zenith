#ifndef WINDSHELL_SHELL_HPP
#define WINDSHELL_SHELL_HPP

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>

#include "config.hpp"
#include "executor.hpp"

namespace windshell
{
    namespace detail
    {
        template <typename Config, bool Enabled = (Config::history_size > 0)>
        struct HistoryStorage
        {
        };

        template <typename Config>
        struct HistoryStorage<Config, true>
        {
            using Entry = std::array<char, Config::max_line_length>;

            std::array<Entry, Config::history_size> entries{};
            std::array<size_t, Config::history_size> lengths{};
            size_t start{};
            size_t count{};
            size_t position{};
            Entry saved_line{};
            size_t saved_length{};
        };
    } // namespace detail

    /**
     * Fixed-capacity terminal editor around CommandExecutor.
     *
     * The command table and any string_view arguments passed to handlers must
     * outlive their use. BasicShell performs no allocation and is not reentrant.
     */
    template <typename Config = DefaultShellConfig>
    class BasicShell
    {
        static_assert(Config::max_line_length > 0,
                      "WindShell line length must be greater than zero");
        static_assert(Config::max_tokens > 0,
                      "WindShell token count must be greater than zero");

    public:
        using PrintCallback = void (*)(std::string_view);
        using ContextPrintCallback = void (*)(void*, std::string_view);

        constexpr BasicShell(const std::span<const Command> command_table,
                             const PrintCallback print_callback)
            : m_executor(command_table), m_print(print_callback)
        {
        }

        constexpr BasicShell(const std::span<const Command> command_table,
                             void* const print_context,
                             const ContextPrintCallback print_callback)
            : m_executor(command_table),
              m_print_context(print_context),
              m_context_print(print_callback)
        {
        }

        void feed(const char c)
        {
            // Treat the LF half of CRLF as part of the previous newline.
            if (c == '\n' && m_swallow_lf)
            {
                m_swallow_lf = false;
                return;
            }
            m_swallow_lf = false;

            if (c == '\r' || c == '\n')
            {
                submit_line();
                m_swallow_lf = (c == '\r');
                return;
            }

            if (c == '\x03') // Ctrl-C
            {
                cancel_line();
                return;
            }
            if (c == '\x01') // Ctrl-A
            {
                cursor_home();
                return;
            }
            if (c == '\x05') // Ctrl-E
            {
                cursor_end();
                return;
            }
            if (c == '\x10') // Ctrl-P
            {
                history_navigate(-1, 1);
                return;
            }
            if (c == '\x0E') // Ctrl-N
            {
                history_navigate(1, 1);
                return;
            }
            if (c == '\x15') // Ctrl-U
            {
                clear_line();
                return;
            }

            if (consume_escape_sequence(c))
            {
                return;
            }

            if (c == '\x1B')
            {
                m_escape_state = EscapeState::escape;
            }
            else if (c == '\b' || c == 0x7F)
            {
                backspace_at_cursor();
            }
            else if (is_valid_input_char(c))
            {
                if (m_line_overflow)
                {
                    return;
                }
                if (m_line_len == m_line_buffer.size())
                {
                    m_line_overflow = true;
                    return;
                }
                insert_at_cursor(c);
            }
        }

        void feed(const std::string_view data)
        {
            for (const char c : data)
            {
                feed(c);
            }
        }

        void show_prompt() const
        {
            write(Config::prompt);
        }

        [[nodiscard]] constexpr std::span<const Command> commands() const
        {
            return m_executor.commands();
        }

    private:
        enum class EscapeState : uint8_t
        {
            normal,
            escape,
            csi,
            csi_parameter
        };

        CommandExecutor<Config::max_tokens> m_executor;
        PrintCallback m_print{};
        void* m_print_context{};
        ContextPrintCallback m_context_print{};
        std::array<char, Config::max_line_length> m_line_buffer{};
        size_t m_line_len{};
        size_t m_cursor{};
        EscapeState m_escape_state{};
        uint16_t m_escape_parameter{};
        bool m_ignore_escape_parameter{};
        bool m_swallow_lf{};
        bool m_line_overflow{};
        [[no_unique_address]] detail::HistoryStorage<Config> m_history{};

        void write(const std::string_view text) const
        {
            if (m_context_print != nullptr)
            {
                m_context_print(m_print_context, text);
            }
            else if (m_print != nullptr)
            {
                m_print(text);
            }
        }

        static constexpr bool is_valid_input_char(const char c)
        {
            return (c >= 0x20 && c <= 0x7E) || c == '\t';
        }

        void submit_line()
        {
            m_escape_state = EscapeState::normal;
            write("\r\n");

            if (m_line_overflow)
            {
                write("Error: Line too long.\r\n");
            }
            else if (m_line_len > 0)
            {
                const DispatchResult result = m_executor.execute(
                    std::string_view(m_line_buffer.data(), m_line_len));
                report_dispatch(result);
                push_history();
            }

            reset_line();
            show_prompt();
        }

        void report_dispatch(const DispatchResult result) const
        {
            switch (result.status)
            {
            case DispatchStatus::empty:
            case DispatchStatus::success:
                return;
            case DispatchStatus::command_not_found:
                write("Error: Command not found.\r\n");
                return;
            case DispatchStatus::invalid_arguments:
                write("Error: Invalid arguments.\r\n");
                if (result.command != nullptr && !result.command->help.empty())
                {
                    write("Usage: ");
                    write(result.command->help);
                    write("\r\n");
                }
                return;
            case DispatchStatus::too_many_tokens:
                write("Error: Too many arguments.\r\n");
                return;
            case DispatchStatus::invalid_handler:
                write("Error: Command handler is unavailable.\r\n");
                return;
            }
        }

        void reset_line()
        {
            m_line_len = 0;
            m_cursor = 0;
            m_line_overflow = false;
            if constexpr (Config::history_size > 0)
            {
                m_history.position = m_history.count;
            }
        }

        void cancel_line()
        {
            write("^C\r\n");
            reset_line();
            m_escape_state = EscapeState::normal;
            show_prompt();
        }

        bool consume_escape_sequence(const char c)
        {
            if (m_escape_state == EscapeState::normal)
            {
                return false;
            }

            if (m_escape_state == EscapeState::escape)
            {
                m_escape_state = EscapeState::normal;
                if (c == '[')
                {
                    m_escape_parameter = 0;
                    m_ignore_escape_parameter = false;
                    m_escape_state = EscapeState::csi;
                    return true;
                }
                return false;
            }

            if (m_escape_state == EscapeState::csi)
            {
                m_escape_state = EscapeState::normal;
                switch (c)
                {
                case 'A': history_navigate(-1, 1); return true;
                case 'B': history_navigate(1, 1); return true;
                case 'C': move_cursor_right(1); return true;
                case 'D': move_cursor_left(1); return true;
                case 'H': cursor_home(); return true;
                case 'F': cursor_end(); return true;
                default:
                    if (c >= '0' && c <= '9')
                    {
                        m_escape_parameter = static_cast<uint16_t>(c - '0');
                        m_escape_state = EscapeState::csi_parameter;
                    }
                    else if (c >= 0x30 && c <= 0x3F)
                    {
                        m_ignore_escape_parameter = true;
                        m_escape_state = EscapeState::csi_parameter;
                    }
                    return true;
                }
            }

            if (c >= '0' && c <= '9')
            {
                const uint16_t digit = static_cast<uint16_t>(c - '0');
                if (!m_ignore_escape_parameter && m_escape_parameter <=
                    (std::numeric_limits<uint16_t>::max() - digit) / 10)
                {
                    m_escape_parameter = static_cast<uint16_t>(m_escape_parameter * 10 + digit);
                }
                return true;
            }

            if (c >= 0x30 && c <= 0x3F)
            {
                m_ignore_escape_parameter = true;
                return true;
            }

            m_escape_state = EscapeState::normal;
            const size_t steps = m_escape_parameter == 0 ? 1 : m_escape_parameter;
            switch (c)
            {
            case 'A':
                if (!m_ignore_escape_parameter)
                {
                    history_navigate(-1, steps);
                }
                break;
            case 'B':
                if (!m_ignore_escape_parameter)
                {
                    history_navigate(1, steps);
                }
                break;
            case 'C':
                if (!m_ignore_escape_parameter)
                {
                    move_cursor_right(steps);
                }
                break;
            case 'D':
                if (!m_ignore_escape_parameter)
                {
                    move_cursor_left(steps);
                }
                break;
            case 'H':
                if (!m_ignore_escape_parameter)
                {
                    cursor_home();
                }
                break;
            case 'F':
                if (!m_ignore_escape_parameter)
                {
                    cursor_end();
                }
                break;
            case '~':
                if (!m_ignore_escape_parameter)
                {
                    switch (m_escape_parameter)
                    {
                    case 1: cursor_home(); break;
                    case 3: delete_at_cursor(); break;
                    case 4: cursor_end(); break;
                    default: break;
                    }
                }
                break;
            default: break;
            }
            return true;
        }

        void move_cursor_left(const size_t steps)
        {
            const size_t distance = std::min(steps, m_cursor);
            for (size_t i = 0; i < distance; ++i)
            {
                --m_cursor;
                write("\b");
            }
        }

        void move_cursor_right(const size_t steps)
        {
            const size_t distance = std::min(steps, m_line_len - m_cursor);
            for (size_t i = 0; i < distance; ++i)
            {
                write(std::string_view(m_line_buffer.data() + m_cursor, 1));
                ++m_cursor;
            }
        }

        void cursor_home()
        {
            move_cursor_left(m_cursor);
        }

        void cursor_end()
        {
            move_cursor_right(m_line_len - m_cursor);
        }

        void insert_at_cursor(const char c)
        {
            for (size_t i = m_line_len; i > m_cursor; --i)
            {
                m_line_buffer[i] = m_line_buffer[i - 1];
            }
            m_line_buffer[m_cursor] = c;
            ++m_line_len;
            ++m_cursor;

            write(std::string_view(m_line_buffer.data() + m_cursor - 1,
                                   m_line_len - m_cursor + 1));
            for (size_t i = 0; i < m_line_len - m_cursor; ++i)
            {
                write("\b");
            }
        }

        void backspace_at_cursor()
        {
            if (m_cursor == 0 || m_line_overflow)
            {
                return;
            }

            --m_cursor;
            for (size_t i = m_cursor; i < m_line_len - 1; ++i)
            {
                m_line_buffer[i] = m_line_buffer[i + 1];
            }
            --m_line_len;

            write("\b");
            if (m_line_len > m_cursor)
            {
                write(std::string_view(m_line_buffer.data() + m_cursor,
                                       m_line_len - m_cursor));
            }
            write(" ");
            for (size_t i = 0; i < m_line_len - m_cursor + 1; ++i)
            {
                write("\b");
            }
        }

        void delete_at_cursor()
        {
            if (m_cursor >= m_line_len || m_line_overflow)
            {
                return;
            }

            for (size_t i = m_cursor; i < m_line_len - 1; ++i)
            {
                m_line_buffer[i] = m_line_buffer[i + 1];
            }
            --m_line_len;
            if (m_cursor < m_line_len)
            {
                write(std::string_view(m_line_buffer.data() + m_cursor,
                                       m_line_len - m_cursor));
            }
            write(" ");
            for (size_t i = 0; i < m_line_len - m_cursor + 1; ++i)
            {
                write("\b");
            }
        }

        void clear_line()
        {
            cursor_home();
            for (size_t i = 0; i < m_line_len; ++i)
            {
                write(" ");
            }
            for (size_t i = 0; i < m_line_len; ++i)
            {
                write("\b");
            }
            m_line_len = 0;
            m_cursor = 0;
            m_line_overflow = false;
            if constexpr (Config::history_size > 0)
            {
                m_history.position = m_history.count;
            }
        }

        void push_history()
        {
            if constexpr (Config::history_size > 0)
            {
                if (m_line_len == 0)
                {
                    return;
                }

                if (m_history.count > 0)
                {
                    const size_t last_index =
                        (m_history.start + m_history.count - 1) % Config::history_size;
                    if (m_line_len == m_history.lengths[last_index] &&
                        std::equal(m_line_buffer.begin(),
                                   m_line_buffer.begin() + static_cast<std::ptrdiff_t>(m_line_len),
                                   m_history.entries[last_index].begin()))
                    {
                        return;
                    }
                }

                size_t index;
                if (m_history.count < Config::history_size)
                {
                    index = (m_history.start + m_history.count) % Config::history_size;
                    ++m_history.count;
                }
                else
                {
                    m_history.start = (m_history.start + 1) % Config::history_size;
                    index = (m_history.start + m_history.count - 1) % Config::history_size;
                }

                std::copy_n(m_line_buffer.begin(), m_line_len,
                            m_history.entries[index].begin());
                m_history.lengths[index] = m_line_len;
            }
        }

        void history_navigate(const int direction, const size_t steps)
        {
            if constexpr (Config::history_size > 0)
            {
                if (m_history.count == 0 || steps == 0)
                {
                    return;
                }

                const size_t previous_length = m_line_len;
                if (direction < 0)
                {
                    if (m_history.position == m_history.count)
                    {
                        m_history.saved_length = m_line_len;
                        std::copy_n(m_line_buffer.begin(), m_line_len,
                                    m_history.saved_line.begin());
                        m_history.position = steps >= m_history.count
                            ? 0
                            : m_history.count - steps;
                    }
                    else if (m_history.position > 0)
                    {
                        m_history.position = steps >= m_history.position
                            ? 0
                            : m_history.position - steps;
                    }
                    else
                    {
                        return;
                    }
                }
                else
                {
                    if (m_history.position < m_history.count)
                    {
                        const size_t remaining = m_history.count - m_history.position;
                        if (steps >= remaining)
                        {
                            m_history.position = m_history.count;
                            m_line_len = m_history.saved_length;
                            std::copy_n(m_history.saved_line.begin(), m_history.saved_length,
                                        m_line_buffer.begin());
                            m_cursor = m_line_len;
                            redraw_line(previous_length);
                            return;
                        }
                        m_history.position += steps;
                    }
                    else
                    {
                        return;
                    }
                }

                const size_t index =
                    (m_history.start + m_history.position) % Config::history_size;
                m_line_len = m_history.lengths[index];
                std::copy_n(m_history.entries[index].begin(), m_line_len,
                            m_line_buffer.begin());
                m_cursor = m_line_len;
                redraw_line(previous_length);
            }
        }

        void redraw_line(const size_t previous_length)
        {
            write("\r");
            show_prompt();
            write(std::string_view(m_line_buffer.data(), m_line_len));
            if (previous_length > m_line_len)
            {
                for (size_t i = 0; i < previous_length - m_line_len; ++i)
                {
                    write(" ");
                }
                for (size_t i = 0; i < previous_length - m_line_len; ++i)
                {
                    write("\b");
                }
            }
        }
    };

    using Shell = BasicShell<DefaultShellConfig>;
} // namespace windshell

#endif // WINDSHELL_SHELL_HPP
