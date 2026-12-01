#ifndef WINDSHELL_COMMAND_HPP
#define WINDSHELL_COMMAND_HPP

#pragma once

#include <cstddef>
#include <span>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include "parser_traits.hpp"

namespace windshell
{
    namespace detail
    {
        template <typename>
        inline constexpr bool always_false = false;

        template <typename ArgsTuple, std::size_t... Is>
        [[nodiscard]] consteval bool all_arguments_parsable(
            std::index_sequence<Is...>)
        {
            return (parsable_argument<std::tuple_element_t<Is, ArgsTuple>> && ...);
        }

        template <typename Parameter, typename Value>
        [[nodiscard]] constexpr decltype(auto) forward_parsed_argument(
            Value& value) noexcept
        {
            static_assert(std::same_as<std::remove_cvref_t<Parameter>, Value>);

            if constexpr (std::is_lvalue_reference_v<Parameter>)
            {
                return static_cast<Parameter>(value);
            }
            else
            {
                return static_cast<Value&&>(value);
            }
        }
    } // namespace detail

    // Extract the signature of a free or static function used as a command.
    // Stateful callables and non-static member functions have no object storage
    // in Command and are therefore intentionally rejected.
    template <typename T>
    struct function_traits
    {
        static_assert(detail::always_false<T>,
            "WindShell commands must be free or static function pointers");
    };

    template <typename R, typename... Args>
    struct function_traits<R(Args...)>
    {
        using return_type = R;
        using args_tuple = std::tuple<Args...>;
        static constexpr std::size_t arity = sizeof...(Args);
        static constexpr bool is_noexcept = false;
    };

    template <typename R, typename... Args>
    struct function_traits<R(Args...) noexcept>
    {
        using return_type = R;
        using args_tuple = std::tuple<Args...>;
        static constexpr std::size_t arity = sizeof...(Args);
        static constexpr bool is_noexcept = true;
    };

    template <typename R, typename... Args>
    struct function_traits<R (*)(Args...)> : function_traits<R(Args...)>
    {
    };

    template <typename R, typename... Args>
    struct function_traits<R (*)(Args...) noexcept> : function_traits<R(Args...) noexcept>
    {
    };

    template <typename R, typename... Args>
    struct function_traits<R (&)(Args...)> : function_traits<R(Args...)>
    {
    };

    template <typename R, typename... Args>
    struct function_traits<R (&)(Args...) noexcept> : function_traits<R(Args...) noexcept>
    {
    };

    // 统一的命令结构体
    struct Command
    {
        std::string_view name;
        std::string_view help;
        bool (*handler)(std::span<std::string_view>); // 擦除了类型的处理函数
    };

    // 编译期生成包装函数
    template <auto Func>
    inline bool command_wrapper(std::span<std::string_view> tokens)
    {
        using Traits = function_traits<decltype(Func)>;
        using ArgsTuple = typename Traits::args_tuple;

        static_assert(
            detail::all_arguments_parsable<ArgsTuple>(
                std::make_index_sequence<Traits::arity>{}),
            "Each command parameter needs a windshell::argument_parser<T> specialization");

        if (tokens.size() != Traits::arity)
        {
            return false;
        }

        if constexpr (Traits::arity == 0)
        {
            Func();
            return true;
        }
        else
        {
            return [&]<std::size_t... Is>(std::index_sequence<Is...>) -> bool
            {
                // Values live only for this invocation. string_view remains a
                // zero-copy view into the shell's input buffer.
                std::tuple<std::optional<parsed_argument_t<
                    std::tuple_element_t<Is, ArgsTuple>>>...> args = {
                    parse_arg<std::tuple_element_t<Is, ArgsTuple>>(tokens[Is])...
                };

                if ((!std::get<Is>(args).has_value() || ...))
                {
                    return false;
                }

                Func(
                    detail::forward_parsed_argument<
                        std::tuple_element_t<Is, ArgsTuple>>(
                        std::get<Is>(args).value())...);
                return true;
            }(std::make_index_sequence<Traits::arity>{});
        }
    }

    // 辅助工厂函数，用于静态构建命令表
    template <auto Func>
    constexpr Command make_command(const std::string_view name, const std::string_view help = "")
    {
        return {name, help, &command_wrapper<Func>};
    }
} // namespace windshell

#endif //WINDSHELL_COMMAND_HPP
