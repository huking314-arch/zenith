#ifndef WILLOW_SPINLOCK_HPP
#define WILLOW_SPINLOCK_HPP


#include <atomic>


struct SpinLock
{
    std::atomic<bool> lock_{false};

    void lock() noexcept
    {
        __disable_irq();
        for (;;)
        {
            if (!lock_.exchange(true, std::memory_order_acquire))
            {
                return;
            }
            while (lock_.load(std::memory_order_relaxed))
            {
                __asm__ __volatile__("yield" ::: "memory");
            }
        }
    }

    void unlock() noexcept
    {
        lock_.store(false, std::memory_order_release);
        __enable_irq();
    }
};


#endif //WILLOW_SPINLOCK_HPP
