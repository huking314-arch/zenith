#ifndef INC_4PI_FLASH_HPP
#define INC_4PI_FLASH_HPP

#include <cstdint>

namespace flash
{

constexpr uint32_t PAGE_SIZE = 256;
constexpr uint32_t SECTOR_SIZE = 4096;
constexpr uint32_t BLOCK_SIZE_64K = 65536;
constexpr uint32_t CHIP_SIZE = 8 * 1024 * 1024;

struct ID
{
    uint8_t manufacturer_id;
    uint8_t memory_type;
    uint8_t capacity;
};

enum class Status : uint8_t
{
    OK = 0,
    ERROR,
    TIMEOUT,
    PARAM_ERROR,
    NOT_FOUND,
};

Status init();
Status reset();
Status read_id(ID& out);
Status read(uint32_t addr, uint8_t* buf, uint32_t len);
Status write_page(uint32_t addr, const uint8_t* buf, uint32_t len);
Status write(uint32_t addr, const uint8_t* buf, uint32_t len);
Status erase_sector_4k(uint32_t addr);
Status erase_block_64k(uint32_t addr);
Status chip_erase();

} // namespace flash

#endif //INC_4PI_FLASH_HPP
