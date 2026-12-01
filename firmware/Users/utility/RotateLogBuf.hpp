#ifndef WILLOW_ROTATELOGBUF_HPP
#define WILLOW_ROTATELOGBUF_HPP

#include <cstddef>
#include <cstring>

template <size_t Size>
class RotatingLogBuffer
{
    static_assert((Size != 0) && ((Size & (Size - 1)) == 0), "Size must be power of 2");

    uint8_t buffer[Size]{};
    static constexpr size_t MASK = Size - 1;

    size_t head{0};
    size_t tail{0};

    [[nodiscard]] uint16_t read_length(const size_t pos) const
    {
        uint16_t len = buffer[pos & MASK];
        len |= static_cast<uint16_t>(buffer[(pos + 1) & MASK]) << 8;
        return len;
    }

public:
    RotatingLogBuffer() = default;

    bool push(const uint8_t* data, uint16_t len)
    {
        if (len == 0) return true;

        const size_t total_len = len + 2;

        if (total_len > Size) return false;

        while (Size - (head - tail) < total_len)
        {
            uint16_t oldest_len = read_length(tail);
            tail += (oldest_len + 2);
        }

        buffer[head & MASK] = static_cast<uint8_t>(len & 0xFF);
        buffer[(head + 1) & MASK] = static_cast<uint8_t>((len >> 8) & 0xFF);
        size_t write_pos = head + 2;

        size_t first_chunk_len = Size - (write_pos & MASK);
        if (first_chunk_len >= len)
        {
            std::memcpy(&buffer[write_pos & MASK], data, len);
        }
        else
        {
            std::memcpy(&buffer[write_pos & MASK], data, first_chunk_len);
            std::memcpy(&buffer[0], data + first_chunk_len, len - first_chunk_len);
        }

        head += total_len;

        return true;
    }

    bool pop(uint8_t* out_data, size_t max_len, uint16_t& out_actual_len)
    {
        if (tail == head)
        {
            return false;
        }

        const uint16_t len = read_length(tail);
        if (len == 0) { tail += 2; return false; }

        const size_t read_pos = tail + 2;

        out_actual_len = len;

        const size_t copy_len = (len > max_len) ? max_len : len;
        const size_t first_chunk_len = Size - (read_pos & MASK);

        if (first_chunk_len >= copy_len)
        {
            std::memcpy(out_data, &buffer[read_pos & MASK], copy_len);
        }
        else
        {
            std::memcpy(out_data, &buffer[read_pos & MASK], first_chunk_len);
            std::memcpy(out_data + first_chunk_len, &buffer[0], copy_len - first_chunk_len);
        }

        tail += (len + 2);

        return true;
    }

    template <typename F>
    void dump(F&& callback) const
    {
        size_t pos = tail;
        while (pos != head)
        {
            const uint16_t len = read_length(pos);
            if (len == 0) { pos += 2; continue; }

            const size_t data_pos = pos + 2;
            const size_t copy_len = len;
            const size_t first_chunk_len = Size - (data_pos & MASK);

            if (first_chunk_len >= copy_len)
            {
                callback(&buffer[data_pos & MASK], len);
            }
            else
            {
                uint8_t tmp[256];
                const uint16_t n = (len > sizeof(tmp)) ? static_cast<uint16_t>(sizeof(tmp)) : len;
                std::memcpy(tmp, &buffer[data_pos & MASK], first_chunk_len);
                if (n > first_chunk_len)
                    std::memcpy(tmp + first_chunk_len, &buffer[0], n - first_chunk_len);
                callback(tmp, n);
            }

            pos += (len + 2);
        }
    }
};

#endif //WILLOW_ROTATELOGBUF_HPP
