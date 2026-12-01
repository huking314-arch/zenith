#include "flash.hpp"

#include "main.h"
#include "octospi.h"

#include <cstring>

namespace flash
{
Status wait_busy(uint32_t timeout_ms);
}

namespace
{

constexpr uint8_t CMD_WRITE_ENABLE = 0x06;
constexpr uint8_t CMD_WRITE_DISABLE = 0x04;
constexpr uint8_t CMD_READ_STATUS1 = 0x05;
constexpr uint8_t CMD_READ_STATUS2 = 0x35;
constexpr uint8_t CMD_READ_STATUS3 = 0x15;
constexpr uint8_t CMD_WRITE_STATUS2 = 0x31;
constexpr uint8_t CMD_READ_ID = 0x9F;
constexpr uint8_t CMD_ENABLE_RESET = 0x66;
constexpr uint8_t CMD_RESET_DEVICE = 0x99;
constexpr uint8_t CMD_SECTOR_ERASE_4K = 0x20;
constexpr uint8_t CMD_BLOCK_ERASE_64K = 0xD8;
constexpr uint8_t CMD_CHIP_ERASE = 0xC7;
constexpr uint8_t CMD_PAGE_PROGRAM_Q = 0x32;
constexpr uint8_t CMD_FAST_READ_QOUT = 0x6B;

constexpr uint8_t SR1_BUSY = 0x01;
constexpr uint8_t SR1_WEL = 0x02;
constexpr uint8_t SR2_QE = 0x02;
constexpr uint8_t DUMMY_CYCLES_READ = 8;
constexpr uint32_t TIMEOUT_DEFAULT_MS = 5000;
constexpr uint8_t EXPECTED_MANUFACTURER_ID = 0xEF;
constexpr uint8_t EXPECTED_CAPACITY = 0x17;

flash::Status send_simple_cmd(uint8_t instruction)
{
    OSPI_RegularCmdTypeDef cmd = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = instruction;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.AddressMode = HAL_OSPI_ADDRESS_NONE;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_NONE;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return flash::Status::ERROR;
    }
    return flash::Status::OK;
}

flash::Status read_status_raw(uint8_t instruction, uint8_t* value)
{
    OSPI_RegularCmdTypeDef cmd = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = instruction;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.AddressMode = HAL_OSPI_ADDRESS_NONE;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_1_LINE;
    cmd.NbData = 1;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return flash::Status::ERROR;
    }
    if (HAL_OSPI_Receive(&hospi1, value, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return flash::Status::ERROR;
    }
    return flash::Status::OK;
}

flash::Status write_enable()
{
    if (send_simple_cmd(CMD_WRITE_ENABLE) != flash::Status::OK)
    {
        return flash::Status::ERROR;
    }
    uint8_t sr1 = 0;
    if (read_status_raw(CMD_READ_STATUS1, &sr1) != flash::Status::OK)
    {
        return flash::Status::ERROR;
    }
    if ((sr1 & SR1_WEL) == 0)
    {
        return flash::Status::ERROR;
    }
    return flash::Status::OK;
}

flash::Status write_status2(uint8_t value)
{
    OSPI_RegularCmdTypeDef cmd = {};

    if (write_enable() != flash::Status::OK)
    {
        return flash::Status::ERROR;
    }

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = CMD_WRITE_STATUS2;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.AddressMode = HAL_OSPI_ADDRESS_NONE;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_1_LINE;
    cmd.NbData = 1;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return flash::Status::ERROR;
    }
    if (HAL_OSPI_Transmit(&hospi1, &value, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return flash::Status::ERROR;
    }
    return flash::wait_busy(TIMEOUT_DEFAULT_MS);
}

bool check_addr_len(uint32_t addr, uint32_t len)
{
    return (len != 0) && (addr < flash::CHIP_SIZE) && ((addr + len) <= flash::CHIP_SIZE);
}

} // namespace

namespace flash
{

Status reset()
{
    if (send_simple_cmd(CMD_ENABLE_RESET) != Status::OK)
    {
        return Status::ERROR;
    }
    if (send_simple_cmd(CMD_RESET_DEVICE) != Status::OK)
    {
        return Status::ERROR;
    }
    HAL_Delay(1);
    return wait_busy(100);
}

Status read_id(ID& out)
{
    OSPI_RegularCmdTypeDef cmd = {};
    uint8_t rx[3] = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = CMD_READ_ID;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.AddressMode = HAL_OSPI_ADDRESS_NONE;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_1_LINE;
    cmd.NbData = 3;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    if (HAL_OSPI_Receive(&hospi1, rx, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }

    out.manufacturer_id = rx[0];
    out.memory_type = rx[1];
    out.capacity = rx[2];
    return Status::OK;
}

Status read_status(uint8_t reg_index, uint8_t* value)
{
    if (value == nullptr)
    {
        return Status::PARAM_ERROR;
    }

    uint8_t instruction = 0;
    switch (reg_index)
    {
    case 1: instruction = CMD_READ_STATUS1; break;
    case 2: instruction = CMD_READ_STATUS2; break;
    case 3: instruction = CMD_READ_STATUS3; break;
    default: return Status::PARAM_ERROR;
    }

    return read_status_raw(instruction, value);
}

Status wait_busy(uint32_t timeout_ms)
{
    uint8_t sr1 = 0;
    uint32_t tick_start = HAL_GetTick();

    do
    {
        if (read_status_raw(CMD_READ_STATUS1, &sr1) != Status::OK)
        {
            return Status::ERROR;
        }
        if ((sr1 & SR1_BUSY) == 0)
        {
            return Status::OK;
        }
    }
    while ((HAL_GetTick() - tick_start) < timeout_ms);

    return Status::TIMEOUT;
}

Status enable_quad_mode()
{
    uint8_t sr2 = 0;
    if (read_status_raw(CMD_READ_STATUS2, &sr2) != Status::OK)
    {
        return Status::ERROR;
    }
    if ((sr2 & SR2_QE) != 0)
    {
        return Status::OK;
    }
    sr2 |= SR2_QE;
    return write_status2(sr2);
}

Status init()
{
    if (reset() != Status::OK)
    {
        return Status::ERROR;
    }

    ID id{};
    if (read_id(id) != Status::OK)
    {
        return Status::ERROR;
    }

    if ((id.manufacturer_id != EXPECTED_MANUFACTURER_ID) || (id.capacity != EXPECTED_CAPACITY))
    {
        return Status::NOT_FOUND;
    }

    if (enable_quad_mode() != Status::OK)
    {
        return Status::ERROR;
    }

    return Status::OK;
}

Status read(uint32_t addr, uint8_t* buf, uint32_t len)
{
    if (buf == nullptr || !check_addr_len(addr, len))
    {
        return Status::PARAM_ERROR;
    }

    OSPI_RegularCmdTypeDef cmd = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = CMD_FAST_READ_QOUT;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.Address = addr;
    cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    cmd.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_4_LINES;
    cmd.NbData = len;
    cmd.DummyCycles = DUMMY_CYCLES_READ;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    if (HAL_OSPI_Receive(&hospi1, buf, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    return Status::OK;
}

Status write_page(uint32_t addr, const uint8_t* buf, uint32_t len)
{
    if (buf == nullptr || len == 0 || !check_addr_len(addr, len))
    {
        return Status::PARAM_ERROR;
    }

    uint32_t page_remain = PAGE_SIZE - (addr % PAGE_SIZE);
    if (len > page_remain)
    {
        return Status::PARAM_ERROR;
    }

    if (write_enable() != Status::OK)
    {
        return Status::ERROR;
    }

    OSPI_RegularCmdTypeDef cmd = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = CMD_PAGE_PROGRAM_Q;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.Address = addr;
    cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    cmd.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_4_LINES;
    cmd.NbData = len;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    if (HAL_OSPI_Transmit(&hospi1, const_cast<uint8_t*>(buf), HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    return wait_busy(TIMEOUT_DEFAULT_MS);
}

Status write(uint32_t addr, const uint8_t* buf, uint32_t len)
{
    if (buf == nullptr || !check_addr_len(addr, len))
    {
        return Status::PARAM_ERROR;
    }

    uint32_t cur_addr = addr;
    uint32_t remaining = len;

    while (remaining > 0)
    {
        uint32_t chunk = PAGE_SIZE - (cur_addr % PAGE_SIZE);
        if (chunk > remaining)
        {
            chunk = remaining;
        }

        if (write_page(cur_addr, buf, chunk) != Status::OK)
        {
            return Status::ERROR;
        }

        cur_addr += chunk;
        buf += chunk;
        remaining -= chunk;
    }

    return Status::OK;
}

Status erase_sector_4k(uint32_t addr)
{
    if (addr >= CHIP_SIZE)
    {
        return Status::PARAM_ERROR;
    }

    if (write_enable() != Status::OK)
    {
        return Status::ERROR;
    }

    OSPI_RegularCmdTypeDef cmd = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = CMD_SECTOR_ERASE_4K;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.Address = addr;
    cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    cmd.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_NONE;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    return wait_busy(TIMEOUT_DEFAULT_MS);
}

Status erase_block_64k(uint32_t addr)
{
    if (addr >= CHIP_SIZE)
    {
        return Status::PARAM_ERROR;
    }

    if (write_enable() != Status::OK)
    {
        return Status::ERROR;
    }

    OSPI_RegularCmdTypeDef cmd = {};

    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.Instruction = CMD_BLOCK_ERASE_64K;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.Address = addr;
    cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    cmd.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode = HAL_OSPI_DATA_NONE;
    cmd.DummyCycles = 0;
    cmd.DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;

    if (HAL_OSPI_Command(&hospi1, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return Status::ERROR;
    }
    return wait_busy(10000);
}

Status chip_erase()
{
    if (write_enable() != Status::OK)
    {
        return Status::ERROR;
    }
    if (send_simple_cmd(CMD_CHIP_ERASE) != Status::OK)
    {
        return Status::ERROR;
    }
    return wait_busy(120000);
}

} // namespace flash
