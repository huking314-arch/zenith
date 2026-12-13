#include "bmi088.hpp"

#include "main.h"
#include "spi.h"

#include <cmath>
#include <cstring>

namespace
{
    constexpr uint8_t BMI088_ACC_CHIP_ID = 0x00;
    constexpr uint8_t BMI088_ACC_CHIP_ID_VALUE = 0x1E;
    constexpr uint8_t BMI088_ACCEL_XOUT_L = 0x12;
    constexpr uint8_t BMI088_TEMP_M = 0x22;
    constexpr uint8_t BMI088_ACC_CONF = 0x40;
    constexpr uint8_t BMI088_ACC_RANGE = 0x41;
    constexpr uint8_t BMI088_INT1_IO_CTRL = 0x53;
    constexpr uint8_t BMI088_INT_MAP_DATA = 0x58;
    constexpr uint8_t BMI088_ACC_PWR_CONF = 0x7C;
    constexpr uint8_t BMI088_ACC_PWR_CTRL = 0x7D;
    constexpr uint8_t BMI088_ACC_SOFTRESET = 0x7E;

    constexpr uint8_t BMI088_GYRO_CHIP_ID = 0x00;
    constexpr uint8_t BMI088_GYRO_CHIP_ID_VALUE = 0x0F;
    constexpr uint8_t BMI088_GYRO_X_L = 0x02;
    constexpr uint8_t BMI088_GYRO_RANGE = 0x0F;
    constexpr uint8_t BMI088_GYRO_BANDWIDTH = 0x10;
    constexpr uint8_t BMI088_GYRO_LPM1 = 0x11;
    constexpr uint8_t BMI088_GYRO_SOFTRESET = 0x14;
    constexpr uint8_t BMI088_GYRO_CTRL = 0x15;
    constexpr uint8_t BMI088_GYRO_INT3_INT4_IO_CONF = 0x16;
    constexpr uint8_t BMI088_GYRO_INT3_INT4_IO_MAP = 0x18;

    constexpr uint8_t BMI088_ACC_SOFTRESET_VALUE = 0xB6;
    constexpr uint8_t BMI088_GYRO_SOFTRESET_VALUE = 0xB6;
    constexpr uint8_t BMI088_ACC_ENABLE_ACC_ON = 0x04;
    constexpr uint8_t BMI088_ACC_PWR_ACTIVE_MODE = 0x00;
    constexpr uint8_t BMI088_ACC_CONF_MUST_SET = 0x80;
    constexpr uint8_t BMI088_ACC_NORMAL = 0x20;
    constexpr uint8_t BMI088_ACC_1600_HZ = 0x0C;
    constexpr uint8_t BMI088_ACC_RANGE_6G = 0x01;
    constexpr uint8_t BMI088_ACC_INT1_IO_ENABLE = 0x08;
    constexpr uint8_t BMI088_ACC_INT1_GPIO_PP = 0x00;
    constexpr uint8_t BMI088_ACC_INT1_GPIO_LOW = 0x00;
    constexpr uint8_t BMI088_ACC_INT1_DRDY_INTERRUPT = 0x04;

    constexpr uint8_t BMI088_GYRO_2000 = 0x00;
    constexpr uint8_t BMI088_GYRO_BANDWIDTH_MUST_SET = 0x80;
    constexpr uint8_t BMI088_GYRO_2000_230_HZ = 0x01;
    constexpr uint8_t BMI088_GYRO_NORMAL_MODE = 0x00;
    constexpr uint8_t BMI088_DRDY_ON = 0x80;
    constexpr uint8_t BMI088_GYRO_INT3_GPIO_PP = 0x00;
    constexpr uint8_t BMI088_GYRO_INT3_GPIO_LOW = 0x00;
    constexpr uint8_t BMI088_GYRO_DRDY_IO_INT3 = 0x01;

    constexpr float BMI088_ACCEL_6G_SEN = 0.00179443359375f;
    constexpr float BMI088_GYRO_2000_SEN = 0.0010652644360316953f;
    constexpr float BMI088_TEMP_FACTOR = 0.125f;
    constexpr float BMI088_TEMP_OFFSET = 23.0f;
    constexpr float DEFAULT_G_NORM = 9.81f;

    constexpr uint32_t SPI_TIMEOUT_MS = 20;
    constexpr size_t SPI_DMA_BUF_SIZE = 16;

    constexpr uint16_t ACCEL_CS_PIN = SPI2_CS0_Pin;
    auto* const ACCEL_CS_PORT = SPI2_CS0_GPIO_Port;
    constexpr uint16_t GYRO_CS_PIN = SPI2_CS1_Pin;
    auto* const GYRO_CS_PORT = SPI2_CS1_GPIO_Port;

    struct InitReg
    {
        uint8_t reg;
        uint8_t value;
        uint8_t err;
    };

    constexpr InitReg kAccelInitTable[] = {
        {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, bmi088::ACC_PWR_CTRL_ERROR},
        {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, bmi088::ACC_PWR_CONF_ERROR},
        {
            BMI088_ACC_CONF, static_cast<uint8_t>(BMI088_ACC_NORMAL | BMI088_ACC_1600_HZ | BMI088_ACC_CONF_MUST_SET),
            bmi088::ACC_CONF_ERROR
        },
        {BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G, bmi088::ACC_RANGE_ERROR},
        {
            BMI088_INT1_IO_CTRL,
            static_cast<uint8_t>(BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW),
            bmi088::INT1_IO_CTRL_ERROR
        },
        {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, bmi088::INT_MAP_DATA_ERROR},
    };

    constexpr InitReg kGyroInitTable[] = {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000, bmi088::GYRO_RANGE_ERROR},
        {
            BMI088_GYRO_BANDWIDTH, static_cast<uint8_t>(BMI088_GYRO_2000_230_HZ | BMI088_GYRO_BANDWIDTH_MUST_SET),
            bmi088::GYRO_BANDWIDTH_ERROR
        },
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, bmi088::GYRO_LPM1_ERROR},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON, bmi088::GYRO_CTRL_ERROR},
        {
            BMI088_GYRO_INT3_INT4_IO_CONF, static_cast<uint8_t>(BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW),
            bmi088::GYRO_INT3_INT4_IO_CONF_ERROR
        },
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, bmi088::GYRO_INT3_INT4_IO_MAP_ERROR},
    };

    bmi088::ImuData g_imu{};
    uint8_t g_error = bmi088::NO_ERROR;
    bool g_initialized = false;

    uint8_t spi_tx_dma_buf[SPI_DMA_BUF_SIZE] __attribute__((section(".RAM_D2")));
    uint8_t spi_rx_dma_buf[SPI_DMA_BUF_SIZE] __attribute__((section(".RAM_D2")));

    void accel_cs(const bool low)
    {
        HAL_GPIO_WritePin(ACCEL_CS_PORT, ACCEL_CS_PIN, low ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }

    void gyro_cs(const bool low)
    {
        HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, low ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }

    bool spi_transfer_dma(const uint8_t* tx, uint8_t* rx, const size_t len)
    {
        if (len == 0 || len > SPI_DMA_BUF_SIZE)
        {
            return false;
        }
        std::memcpy(spi_tx_dma_buf, tx, len);
        std::memset(spi_rx_dma_buf, 0, len);

        if (HAL_SPI_TransmitReceive_DMA(&hspi2, spi_tx_dma_buf, spi_rx_dma_buf, static_cast<uint16_t>(len)) != HAL_OK)
        {
            return false;
        }

        const uint32_t t0 = HAL_GetTick();
        while (HAL_SPI_GetState(&hspi2) != HAL_SPI_STATE_READY)
        {
            if ((HAL_GetTick() - t0) > SPI_TIMEOUT_MS)
            {
                HAL_SPI_Abort(&hspi2);
                return false;
            }
        }

        if (rx != nullptr)
        {
            std::memcpy(rx, spi_rx_dma_buf, len);
        }
        return true;
    }

    bool accel_write_reg(const uint8_t reg, const uint8_t value)
    {
        const uint8_t tx[2] = {reg, value};
        gyro_cs(false);
        accel_cs(true);
        const bool ok = spi_transfer_dma(tx, nullptr, sizeof(tx));
        accel_cs(false);
        return ok;
    }

    bool gyro_write_reg(uint8_t reg, uint8_t value)
    {
        const uint8_t tx[2] = {reg, value};
        accel_cs(false);
        gyro_cs(true);
        const bool ok = spi_transfer_dma(tx, nullptr, sizeof(tx));
        gyro_cs(false);
        return ok;
    }

    bool accel_read_regs(const uint8_t reg, uint8_t* out, const uint8_t len)
    {
        if (len == 0 || len > (SPI_DMA_BUF_SIZE - 2))
        {
            return false;
        }
        uint8_t tx[SPI_DMA_BUF_SIZE] = {};
        uint8_t rx[SPI_DMA_BUF_SIZE] = {};
        tx[0] = static_cast<uint8_t>(reg | 0x80U);
        tx[1] = 0x55U;
        for (uint8_t i = 0; i < len; ++i)
        {
            tx[2 + i] = 0x55U;
        }

        gyro_cs(false);
        accel_cs(true);
        bool ok = spi_transfer_dma(tx, rx, static_cast<size_t>(len + 2));
        accel_cs(false);
        if (!ok)
        {
            return false;
        }

        std::memcpy(out, &rx[2], len);
        return true;
    }

    bool gyro_read_regs(const uint8_t reg, uint8_t* out, const uint8_t len)
    {
        if (len == 0 || len > (SPI_DMA_BUF_SIZE - 1))
        {
            return false;
        }
        uint8_t tx[SPI_DMA_BUF_SIZE] = {};
        uint8_t rx[SPI_DMA_BUF_SIZE] = {};
        tx[0] = static_cast<uint8_t>(reg | 0x80U);
        for (uint8_t i = 0; i < len; ++i)
        {
            tx[1 + i] = 0x55U;
        }

        accel_cs(false);
        gyro_cs(true);
        const bool ok = spi_transfer_dma(tx, rx, static_cast<size_t>(len + 1));
        gyro_cs(false);
        if (!ok)
        {
            return false;
        }

        std::memcpy(out, &rx[1], len);
        return true;
    }

    bool accel_read_reg(const uint8_t reg, uint8_t& value)
    {
        return accel_read_regs(reg, &value, 1);
    }

    bool gyro_read_reg(const uint8_t reg, uint8_t& value)
    {
        return gyro_read_regs(reg, &value, 1);
    }

    uint8_t init_accel()
    {
        uint8_t who = 0;
        if (!accel_read_reg(BMI088_ACC_CHIP_ID, who))
        {
            return bmi088::NO_SENSOR;
        }

        accel_write_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
        HAL_Delay(100);
        accel_write_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
        HAL_Delay(100);
        accel_read_reg(BMI088_ACC_CHIP_ID, who);

        if (!accel_read_reg(BMI088_ACC_CHIP_ID, who) || who != BMI088_ACC_CHIP_ID_VALUE)
        {
            return bmi088::NO_SENSOR;
        }

        uint8_t local_error = bmi088::NO_ERROR;
        for (const auto& [reg, value, err] : kAccelInitTable)
        {
            if (!accel_write_reg(reg, value))
            {
                local_error |= err;
                continue;
            }
            HAL_Delay(1);
            if (uint8_t readback = 0; !accel_read_reg(reg, readback) || readback != value)
            {
                local_error |= err;
            }
        }
        return local_error;
    }

    uint8_t init_gyro()
    {
        uint8_t who = 0;
        if (!gyro_read_reg(BMI088_GYRO_CHIP_ID, who))
        {
            return bmi088::NO_SENSOR;
        }

        gyro_write_reg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
        HAL_Delay(80);

        if (!gyro_read_reg(BMI088_GYRO_CHIP_ID, who) || who != BMI088_GYRO_CHIP_ID_VALUE)
        {
            return bmi088::NO_SENSOR;
        }

        uint8_t local_error = bmi088::NO_ERROR;
        for (const auto& [reg, value, err] : kGyroInitTable)
        {
            if (!gyro_write_reg(reg, value))
            {
                local_error |= err;
                continue;
            }
            HAL_Delay(1);
            if (uint8_t readback = 0; !gyro_read_reg(reg, readback) || readback != value)
            {
                local_error |= err;
            }
        }
        return local_error;
    }

    void calibrate_offset_impl()
    {
        constexpr int sample_count = 400;
        float gyro_sum[3] = {0.0f, 0.0f, 0.0f};
        float g_sum = 0.0f;

        uint8_t accel_buf[6] = {};
        uint8_t gyro_buf[6] = {};

        for (int i = 0; i < sample_count; ++i)
        {
            if (!accel_read_regs(BMI088_ACCEL_XOUT_L, accel_buf, 6) ||
                !gyro_read_regs(BMI088_GYRO_X_L, gyro_buf, 6))
            {
                continue;
            }

            const auto ax_raw = static_cast<int16_t>((accel_buf[1] << 8) | accel_buf[0]);
            const auto ay_raw = static_cast<int16_t>((accel_buf[3] << 8) | accel_buf[2]);
            const auto az_raw = static_cast<int16_t>((accel_buf[5] << 8) | accel_buf[4]);
            const float ax = static_cast<float>(ax_raw) * BMI088_ACCEL_6G_SEN;
            const float ay = static_cast<float>(ay_raw) * BMI088_ACCEL_6G_SEN;
            const float az = static_cast<float>(az_raw) * BMI088_ACCEL_6G_SEN;
            g_sum += std::sqrt(ax * ax + ay * ay + az * az);

            const auto gx_raw = static_cast<int16_t>((gyro_buf[1] << 8) | gyro_buf[0]);
            const auto gy_raw = static_cast<int16_t>((gyro_buf[3] << 8) | gyro_buf[2]);
            const auto gz_raw = static_cast<int16_t>((gyro_buf[5] << 8) | gyro_buf[4]);
            gyro_sum[0] += static_cast<float>(gx_raw) * BMI088_GYRO_2000_SEN;
            gyro_sum[1] += static_cast<float>(gy_raw) * BMI088_GYRO_2000_SEN;
            gyro_sum[2] += static_cast<float>(gz_raw) * BMI088_GYRO_2000_SEN;
            HAL_Delay(1);
        }

        g_imu.g_norm = g_sum / sample_count;
        if (g_imu.g_norm < 1e-3f)
        {
            g_imu.g_norm = DEFAULT_G_NORM;
        }
        g_imu.accel_scale = 9.81f / g_imu.g_norm;
        g_imu.gyro_offset[0] = gyro_sum[0] / sample_count;
        g_imu.gyro_offset[1] = gyro_sum[1] / sample_count;
        g_imu.gyro_offset[2] = gyro_sum[2] / sample_count;

        uint8_t temp_buf[2] = {};
        if (accel_read_regs(BMI088_TEMP_M, temp_buf, 2))
        {
            auto temp_raw = static_cast<int16_t>((temp_buf[0] << 3) | (temp_buf[1] >> 5));
            if (temp_raw > 1023)
            {
                temp_raw -= 2048;
            }
            g_imu.temp_when_cali = static_cast<float>(temp_raw) * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
        }
        else
        {
            g_imu.temp_when_cali = 25.0f;
        }
    }
} // namespace

namespace bmi088
{
    // 对外的静止零偏标定入口：转发到文件内的实现（会阻塞十余毫秒）。
    void calibrate_offset()
    {
        calibrate_offset_impl();
    }

    uint8_t init(const bool calibrate)
    {
        accel_cs(false);
        gyro_cs(false);

        g_imu.accel_scale = 1.0f;
        g_imu.gyro_offset[0] = 0.0f;
        g_imu.gyro_offset[1] = 0.0f;
        g_imu.gyro_offset[2] = 0.0f;
        g_imu.g_norm = DEFAULT_G_NORM;
        g_imu.temp_when_cali = 25.0f;

        g_error = NO_ERROR;
        g_error |= init_accel();
        g_error |= init_gyro();

        if (calibrate)
        {
            calibrate_offset_impl();
        }

        g_initialized = (g_error == NO_ERROR);
        return g_error;
    }

    void read()
    {
        if (!g_initialized)
        {
            return;
        }

        uint8_t accel_buf[6] = {};
        uint8_t gyro_buf[6] = {};
        uint8_t temp_buf[2] = {};

        if (accel_read_regs(BMI088_ACCEL_XOUT_L, accel_buf, 6))
        {
            const auto ax_raw = static_cast<int16_t>((accel_buf[1] << 8) | accel_buf[0]);
            const auto ay_raw = static_cast<int16_t>((accel_buf[3] << 8) | accel_buf[2]);
            const auto az_raw = static_cast<int16_t>((accel_buf[5] << 8) | accel_buf[4]);
            g_imu.accel[0] = static_cast<float>(ax_raw) * BMI088_ACCEL_6G_SEN * g_imu.accel_scale;
            g_imu.accel[1] = static_cast<float>(ay_raw) * BMI088_ACCEL_6G_SEN * g_imu.accel_scale;
            g_imu.accel[2] = static_cast<float>(az_raw) * BMI088_ACCEL_6G_SEN * g_imu.accel_scale;
        }

        if (gyro_read_regs(BMI088_GYRO_X_L, gyro_buf, 6))
        {
            const auto gx_raw = static_cast<int16_t>((gyro_buf[1] << 8) | gyro_buf[0]);
            const auto gy_raw = static_cast<int16_t>((gyro_buf[3] << 8) | gyro_buf[2]);
            const auto gz_raw = static_cast<int16_t>((gyro_buf[5] << 8) | gyro_buf[4]);
            g_imu.gyro[0] = static_cast<float>(gx_raw) * BMI088_GYRO_2000_SEN - g_imu.gyro_offset[0];
            g_imu.gyro[1] = static_cast<float>(gy_raw) * BMI088_GYRO_2000_SEN - g_imu.gyro_offset[1];
            g_imu.gyro[2] = static_cast<float>(gz_raw) * BMI088_GYRO_2000_SEN - g_imu.gyro_offset[2];
        }

        if (accel_read_regs(BMI088_TEMP_M, temp_buf, 2))
        {
            auto temp_raw = static_cast<int16_t>((temp_buf[0] << 3) | (temp_buf[1] >> 5));
            if (temp_raw > 1023)
            {
                temp_raw -= 2048;
            }
            g_imu.temperature = static_cast<float>(temp_raw) * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
        }
    }

    const ImuData& data()
    {
        return g_imu;
    }
} // namespace bmi088
