/**
 * FAL port for STM32H723 internal flash.
 *
 * STM32H723VGTx: 1 MB single bank, 8 sectors x 128 KB.
 * Minimum write unit: 256-bit (32-byte) flash word.
 * Each flash word can only be programmed once after erase (ECC constraint).
 */

extern "C" {
#include <fal.h>
}

#include "main.h"

#include <cstring>
#include <cstdint>

namespace
{

constexpr uint32_t FLASH_BASE_VAL   = 0x08000000;
constexpr uint32_t FLASH_SIZE_VAL   = 1024 * 1024;
constexpr uint32_t FLASH_SEC_SIZE   = 128 * 1024;
constexpr uint32_t FLASH_WORD_BYTES = 32;

static int init(void)
{
    return 0;
}

static int read(long offset, uint8_t* buf, size_t size)
{
    if (buf == nullptr || size == 0)
    {
        return 0;
    }

    uint32_t addr = FLASH_BASE_VAL + static_cast<uint32_t>(offset);

    if (addr + size > FLASH_BASE_VAL + FLASH_SIZE_VAL)
    {
        return -1;
    }

    std::memcpy(buf, reinterpret_cast<const void*>(static_cast<uintptr_t>(addr)), size);
    return static_cast<int>(size);
}

static int write(long offset, const uint8_t* buf, size_t size)
{
    if (buf == nullptr || size == 0)
    {
        return 0;
    }

    uint32_t addr = FLASH_BASE_VAL + static_cast<uint32_t>(offset);

    if (addr + size > FLASH_BASE_VAL + FLASH_SIZE_VAL)
    {
        return -1;
    }

    SCB_CleanInvalidateDCache();

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    size_t remaining = size;
    const uint8_t* src = buf;
    uint32_t cur_addr = addr;

    size_t head_align = FLASH_WORD_BYTES - (cur_addr & (FLASH_WORD_BYTES - 1));
    if (head_align != FLASH_WORD_BYTES && remaining > 0)
    {
        uint32_t aligned_addr = cur_addr & ~(FLASH_WORD_BYTES - 1);
        uint32_t word[8];

        std::memcpy(word, reinterpret_cast<const void*>(static_cast<uintptr_t>(aligned_addr)),
                    FLASH_WORD_BYTES);
        size_t n = (remaining < head_align) ? remaining : head_align;
        std::memcpy(reinterpret_cast<uint8_t*>(word) + (cur_addr - aligned_addr), src, n);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, aligned_addr,
                              reinterpret_cast<uintptr_t>(word)) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return -1;
        }

        src += n;
        cur_addr += n;
        remaining -= n;
    }

    while (remaining >= FLASH_WORD_BYTES)
    {
        uint32_t word[8];
        std::memcpy(word, src, FLASH_WORD_BYTES);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, cur_addr,
                              reinterpret_cast<uintptr_t>(word)) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return -1;
        }

        src += FLASH_WORD_BYTES;
        cur_addr += FLASH_WORD_BYTES;
        remaining -= FLASH_WORD_BYTES;
    }

    if (remaining > 0)
    {
        uint32_t aligned_addr = cur_addr & ~(FLASH_WORD_BYTES - 1);
        uint32_t word[8];

        std::memcpy(word, reinterpret_cast<const void*>(static_cast<uintptr_t>(aligned_addr)),
                    FLASH_WORD_BYTES);
        std::memcpy(reinterpret_cast<uint8_t*>(word) + (cur_addr - aligned_addr), src, remaining);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, aligned_addr,
                              reinterpret_cast<uintptr_t>(word)) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return -1;
        }
    }

    HAL_FLASH_Lock();
    return static_cast<int>(size);
}

static int erase(long offset, size_t size)
{
    if (size == 0)
    {
        return 0;
    }

    uint32_t addr = FLASH_BASE_VAL + static_cast<uint32_t>(offset);

    if (addr + size > FLASH_BASE_VAL + FLASH_SIZE_VAL)
    {
        return -1;
    }

    uint32_t first_sector = (addr - FLASH_BASE_VAL) / FLASH_SEC_SIZE;
    uint32_t last_sector  = (addr + size - 1 - FLASH_BASE_VAL) / FLASH_SEC_SIZE;
    uint32_t nb_sectors   = last_sector - first_sector + 1;

    SCB_CleanInvalidateDCache();

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    FLASH_EraseInitTypeDef erase_init = {};
    erase_init.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase_init.Banks        = FLASH_BANK_1;
    erase_init.Sector       = first_sector;
    erase_init.NbSectors    = nb_sectors;
    erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_4;

    uint32_t sector_error = 0;
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase_init, &sector_error);

    HAL_FLASH_Lock();

    if (status != HAL_OK)
    {
        return -1;
    }

    return static_cast<int>(size);
}

} // namespace

extern "C" const struct fal_flash_dev stm32h7_onchip_flash =
{
    .name       = "stm32_onchip",
    .addr       = 0x08000000,
    .len        = 1024 * 1024,
    .blk_size   = 128 * 1024,
    .ops        = {init, read, write, erase},
    .write_gran = 256
};
