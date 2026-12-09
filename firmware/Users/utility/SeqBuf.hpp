#ifndef INC_4PI_SEQBUF_HPP
#define INC_4PI_SEQBUF_HPP

#include <atomic>
#include <type_traits>

#include "cmsis_os2.h"
#include "stm32h7xx.h"   // __get_IPSR 由 core_cm7.h 提供

template <typename T>

class SeqBuf
{
    static_assert(std::is_trivial_v<T>);

public:
    // no lock
    void write(const T& val)
    {
        // 1. mark as writing (make version odd)
        m_version.fetch_add(1, std::memory_order_relaxed);

        // 2. write data (non-atomic copy)
        m_data = val;

        // 3. publish: make version even again and release prior stores
        m_version.fetch_add(1, std::memory_order_release);
    }

    template <typename
        Func>

    void manipulate(Func&& func)
    {
        // mark as writing
        m_version.fetch_add(1, std::memory_order_relaxed);

        func(m_data);

        // publish changes
        m_version.fetch_add(1, std::memory_order_release);
    };

    // optimistic reading
    T read()
    {
        T val;
        uint32_t v1, v2{};
        uint32_t spins = 0;
        do
        {
            // 1. get version

            v1 = m_version.load(std::memory_order_acquire);

            // odd -> someone's writing, keep waiting...
            if (v1 & 1)
            {
                if (__get_IPSR() == 0 && ++spins >= 128)
                {
                    spins = 0;
                    osDelay(1);
                }
                continue;
            }

            // copy data (the acquire load above pairs with the writer's release)
            val = m_data;

            // 3. get version again
            v2 = m_version.load(std::memory_order_acquire);

            // 4. version changed(v1 != v2) means data corrupted, retry.
            if (v1 != v2)
            {
                if (__get_IPSR() == 0 && ++spins >= 128)
                {
                    spins = 0;
                    osDelay(1);
                }
            }
        }
        while (v1 != v2);

        return val;
    }

private:
    T m_data{};
    std::atomic<uint32_t> m_version{0};
};


#endif //INC_4PI_SEQBUF_HPP
