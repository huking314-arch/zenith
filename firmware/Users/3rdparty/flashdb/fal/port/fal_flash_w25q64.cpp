/**
 * FAL port for W25Q64 external NOR flash (OctoSPI).
 *
 * W25Q64: 8 MB, 4 KB sector erase, 64 KB block erase, 256-byte page.
 * Uses the existing flash module (flash.hpp / 4pi_flash library).
 */

extern "C" {
#include <fal.h>
}

#include "flash.hpp"

#include <cstdint>

namespace
{

static int init(void)
{
    flash::Status st = flash::init();
    if (st != flash::Status::OK)
    {
        return -1;
    }
    return 0;
}

static int read(long offset, uint8_t* buf, size_t size)
{
    if (buf == nullptr || size == 0)
    {
        return 0;
    }

    flash::Status st = flash::read(static_cast<uint32_t>(offset), buf,
                                    static_cast<uint32_t>(size));
    if (st != flash::Status::OK)
    {
        return -1;
    }
    return static_cast<int>(size);
}

static int write(long offset, const uint8_t* buf, size_t size)
{
    if (buf == nullptr || size == 0)
    {
        return 0;
    }

    flash::Status st = flash::write(static_cast<uint32_t>(offset), buf,
                                     static_cast<uint32_t>(size));
    if (st != flash::Status::OK)
    {
        return -1;
    }
    return static_cast<int>(size);
}

static int erase(long offset, size_t size)
{
    if (size == 0)
    {
        return 0;
    }

    uint32_t addr = static_cast<uint32_t>(offset);
    size_t remaining = size;

    while (remaining > 0)
    {
        flash::Status st;

        // Use 64K block erase for large contiguous chunks
        if (remaining >= flash::BLOCK_SIZE_64K && (addr % flash::BLOCK_SIZE_64K) == 0)
        {
            st = flash::erase_block_64k(addr);
            if (st != flash::Status::OK)
            {
                return -1;
            }
            addr += flash::BLOCK_SIZE_64K;
            remaining -= flash::BLOCK_SIZE_64K;
        }
        else
        {
            st = flash::erase_sector_4k(addr);
            if (st != flash::Status::OK)
            {
                return -1;
            }
            addr += flash::SECTOR_SIZE;
            remaining -= flash::SECTOR_SIZE;
        }
    }

    return static_cast<int>(size);
}

} // namespace

extern "C" const struct fal_flash_dev w25q64_flash =
{
    .name       = "w25q64",
    .addr       = 0,
    .len        = 8 * 1024 * 1024,
    .blk_size   = 4096,
    .ops        = {init, read, write, erase},
    .write_gran = 1
};
