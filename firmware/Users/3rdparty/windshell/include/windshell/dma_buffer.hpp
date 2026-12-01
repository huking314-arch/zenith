#ifndef WINDSHELL_DMA_BUFFER_HPP
#define WINDSHELL_DMA_BUFFER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace windshell
{
    enum class DmaSyncStatus : std::uint8_t
    {
        no_data,
        consumed,
        overrun,
        unchanged_position,
        invalid_ndtr,
        producer_count_regressed,
        mode_mismatch
    };

    struct DmaSyncResult
    {
        DmaSyncStatus status{DmaSyncStatus::no_data};
        std::size_t bytes_fed{};
        std::uint64_t bytes_dropped{};

        [[nodiscard]] constexpr bool has_data() const noexcept
        {
            return bytes_fed != 0;
        }
    };

    /**
     * Fixed-capacity storage for a circular DMA receiver.
     *
     * FeedTarget is intentionally generic: it only needs a
     * `feed(std::string_view)` member. Before synchronizing, the caller must
     * make DMA writes visible to the CPU (including any required cache
     * invalidation) and prevent the unread region from changing while it is
     * being consumed.
     */
    template <std::size_t Capacity = 256>
    class DmaRingBuffer
    {
        static_assert(Capacity > 0, "DmaRingBuffer capacity must be greater than zero");

    public:
        DmaRingBuffer() = default;

        void reset()
        {
            m_buffer.fill('\0');
            m_read_idx = 0;
            m_total_bytes_consumed = 0;
            m_sync_mode = SyncMode::none;
        }

        [[nodiscard]] std::uint8_t* data() noexcept
        {
            return reinterpret_cast<std::uint8_t*>(m_buffer.data());
        }

        [[nodiscard]] const std::uint8_t* data() const noexcept
        {
            return reinterpret_cast<const std::uint8_t*>(m_buffer.data());
        }

        [[nodiscard]] static constexpr std::size_t size() noexcept
        {
            return Capacity;
        }

        /**
         * Synchronize from an STM32-style decrementing NDTR snapshot.
         *
         * This overload preserves the original calling convention while
         * accepting any feed target. A single NDTR value contains only a ring
         * position: an unchanged position cannot distinguish no input from one
         * or more complete DMA laps. Likewise, hidden laps cannot be detected
         * when the position did change. `unchanged_position` exposes this
         * ambiguity; use sync_and_feed_total() when overrun detection matters.
         */
        template <typename FeedTarget>
        DmaSyncResult sync_and_feed(FeedTarget& target, const std::size_t current_ndtr)
        {
            if (current_ndtr > Capacity)
            {
                return {DmaSyncStatus::invalid_ndtr, 0, 0};
            }
            if (m_sync_mode == SyncMode::total_count)
            {
                return {DmaSyncStatus::mode_mismatch, 0, 0};
            }

            m_sync_mode = SyncMode::ndtr;
            const std::size_t write_idx = (Capacity - current_ndtr) % Capacity;
            if (write_idx == m_read_idx)
            {
                return {DmaSyncStatus::unchanged_position, 0, 0};
            }

            const std::size_t bytes_available =
                write_idx > m_read_idx
                    ? write_idx - m_read_idx
                    : Capacity - m_read_idx + write_idx;
            feed_from(target, m_read_idx, bytes_available);
            m_read_idx = write_idx;
            return {DmaSyncStatus::consumed, bytes_available, 0};
        }

        /**
         * Synchronize using a monotonically increasing producer byte count.
         *
         * The count starts at zero with this buffer (and must be reset along
         * with it). Unlike an NDTR snapshot, it makes exact full laps visible.
         * If more than Capacity bytes arrived since the previous call, the
         * oldest bytes are already overwritten: the newest Capacity bytes are
         * fed and the result reports `overrun` plus the exact dropped count.
         */
        template <typename FeedTarget>
        [[nodiscard]] DmaSyncResult sync_and_feed_total(
            FeedTarget& target,
            const std::uint64_t total_bytes_written)
        {
            if (m_sync_mode == SyncMode::ndtr)
            {
                return {DmaSyncStatus::mode_mismatch, 0, 0};
            }
            if (total_bytes_written < m_total_bytes_consumed)
            {
                return {DmaSyncStatus::producer_count_regressed, 0, 0};
            }

            m_sync_mode = SyncMode::total_count;
            const std::uint64_t available = total_bytes_written - m_total_bytes_consumed;
            if (available == 0)
            {
                return {DmaSyncStatus::no_data, 0, 0};
            }

            const std::uint64_t capacity = Capacity;
            const std::uint64_t bytes_dropped = available > capacity ? available - capacity : 0;
            const std::size_t bytes_to_feed = static_cast<std::size_t>(
                available > capacity ? capacity : available);
            const std::uint64_t first_byte = total_bytes_written - bytes_to_feed;
            const std::size_t first_idx = static_cast<std::size_t>(first_byte % capacity);

            feed_from(target, first_idx, bytes_to_feed);
            m_total_bytes_consumed = total_bytes_written;
            m_read_idx = static_cast<std::size_t>(total_bytes_written % capacity);

            return {
                bytes_dropped == 0 ? DmaSyncStatus::consumed : DmaSyncStatus::overrun,
                bytes_to_feed,
                bytes_dropped
            };
        }

    private:
        enum class SyncMode : std::uint8_t
        {
            none,
            ndtr,
            total_count
        };

        template <typename FeedTarget>
        void feed_from(FeedTarget& target, const std::size_t first_idx, const std::size_t length)
        {
            const std::size_t first_length =
                length < Capacity - first_idx ? length : Capacity - first_idx;
            if (first_length != 0)
            {
                target.feed(std::string_view(m_buffer.data() + first_idx, first_length));
            }

            const std::size_t second_length = length - first_length;
            if (second_length != 0)
            {
                target.feed(std::string_view(m_buffer.data(), second_length));
            }
        }

        std::array<char, Capacity> m_buffer{};
        std::size_t m_read_idx{};
        std::uint64_t m_total_bytes_consumed{};
        SyncMode m_sync_mode{SyncMode::none};
    };
}

#endif // WINDSHELL_DMA_BUFFER_HPP
