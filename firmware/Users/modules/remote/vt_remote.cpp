#include "vt_remote.hpp"

#include "RPL/Deserializer.hpp"
#include "RPL/Parser.hpp"
#include "RPL/Packets/VT03RemotePacket.hpp"
#include "RPL/Packets/RoboMaster/CustomControllerData.hpp"
#include "RPL/Packets/RoboMaster/RemoteControl.hpp"
#include "logging.h"
#include "state.hpp"
#include "windshell.hpp"

#include <cstring>
#include <string_view>

namespace remote
{
    namespace
    {
        Config g_cfg{};
        alignas(32) windshell::DmaRingBuffer<512> g_rx_rb __attribute__((section(".RAM_D2")));

        struct InputBatch
        {
            uint8_t data[g_rx_rb.size()];
            std::size_t size;

            void feed(std::string_view chunk)
            {
                std::memcpy(data + size, chunk.data(), chunk.size());
                size += chunk.size();
            }
        };
    }

    bool init(const Config& cfg)
    {
        if (!cfg.uart || !cfg.uart->hdmarx)
            return false;

        g_cfg = cfg;
        g_rx_rb.reset();
        state::write(RemoteState{});
        state::write(CustomControllerState{});
        const auto status = HAL_UART_Receive_DMA(cfg.uart, g_rx_rb.data(), g_rx_rb.size());
        if (status != HAL_OK)
        {
            log_err("Remote: RX DMA start failed (%d)", static_cast<int>(status));
            return false;
        }
        return true;
    }

    void poll()
    {
        if (!g_cfg.uart || !g_cfg.uart->hdmarx)
            return;

        static InputBatch batch;
        batch.size = 0;
        const auto result = g_rx_rb.sync_and_feed(batch, __HAL_DMA_GET_COUNTER(g_cfg.uart->hdmarx));
        if (result.status == windshell::DmaSyncStatus::invalid_ndtr)
        {
            log_err("Remote: invalid UART RX DMA count");
            return;
        }
        if (result.has_data())
            feedBytes({batch.data, batch.size});

        // TODO(chassis): Even with no bytes, check each online state's unsigned
        // HAL_GetTick() - last_rx_ms against g_cfg.timeout_ms. On expiry publish
        // a zero/offline snapshot for that stream so stale inputs cannot be used.
    }

    void feedBytes(std::span<const uint8_t> bytes)
    {
        // TODO(chassis): Keep RPL::Deserializer<VT03RemotePacket, CustomControllerData, RemoteControl>
        // and RPL::Parser<VT03RemotePacket, CustomControllerData, RemoteControl> across batches.
        // Map valid remote packets to RemoteState; copy 0x0302 to CustomControllerState.
        // Update online, last_rx_ms and rx_count only for the stream that received a valid frame.
        (void)bytes;
    }

    float normalizeStick(uint16_t raw, float deadband)
    {
        // TODO(chassis): Map 364..1684 about center 1024 to [-1, 1], clamp and apply deadband.
        (void)raw;
        (void)deadband;
        return 0.0f;
    }
}
