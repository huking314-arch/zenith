#ifndef WINDSHELL_PARSE_TRAITS_HPP
#define WINDSHELL_PARSE_TRAITS_HPP

#pragma once

#include <charconv>
#include <concepts>
#include <optional>
#include <string_view>
#include <system_error>
#include <type_traits>

namespace windshell
{
    // Types parsed by the built-in numeric parser.
    template <typename T>
    concept arithmetic_parsable =
        (std::integral<T> || std::floating_point<T>) && !std::same_as<T, bool>;

    // String views are passed through without allocating or copying.
    template <typename T>
    concept string_view_type =
        std::same_as<T, std::string_view>;

    // bool has a small, explicit set of accepted spellings.
    template <typename T>
    concept bool_type =
        std::same_as<T, bool>;

    // Custom argument types can opt in by specializing this class template:
    //
    // template <>
    // struct windshell::argument_parser<MyType>
    // {
    //     static std::optional<MyType> parse(std::string_view input);
    // };
    //
    // Parsers return std::nullopt when the complete token is not valid. The
    // parsed value is kept on the stack and passed to the command immediately.
    template <typename T>
    struct argument_parser;

    template <arithmetic_parsable T>
    struct argument_parser<T>
    {
        [[nodiscard]] static std::optional<T> parse(const std::string_view input)
        {
            if (input.empty())
            {
                return std::nullopt;
            }

            T value{};
            const auto [ptr, ec] = std::from_chars(
                input.data(), input.data() + input.size(), value);

            if (ec == std::errc{} && ptr == input.data() + input.size())
            {
                return value;
            }
            return std::nullopt;
        }
    };

    template <>
    struct argument_parser<bool>
    {
        [[nodiscard]] static constexpr std::optional<bool> parse(
            const std::string_view input) noexcept
        {
            if (input == "1" || input == "true" || input == "on")
            {
                return true;
            }
            if (input == "0" || input == "false" || input == "off")
            {
                return false;
            }
            return std::nullopt;
        }
    };

    template <>
    struct argument_parser<std::string_view>
    {
        [[nodiscard]] static constexpr std::optional<std::string_view> parse(
            const std::string_view input) noexcept
        {
            return input;
        }
    };

    template <typename T>
    using parsed_argument_t = std::remove_cvref_t<T>;

    template <typename T>
    concept parsable_argument = requires(const std::string_view input)
    {
        {
            argument_parser<parsed_argument_t<T>>::parse(input)
        } -> std::same_as<std::optional<parsed_argument_t<T>>>;
    };

    // Compatibility entry point used by command_wrapper and available to users
    // who previously called parse_arg<T>() directly.
    template <typename T>
        requires parsable_argument<T>
    [[nodiscard]] inline std::optional<parsed_argument_t<T>> parse_arg(
        const std::string_view input)
    {
        return argument_parser<parsed_argument_t<T>>::parse(input);
    }
} // namespace windshell

#endif //WINDSHELL_PARSE_TRAITS_HPP
