#include "ui_dashboard.hpp"

#include "cmsis_os2.h"
#include "island.hpp"
#include "logging.h"
#include "state.hpp"
#include "supercap.hpp"
#include "ui_draw.hpp"

#include <atomic>
#include <cstdint>

extern "C" {
extern UART_HandleTypeDef huart1;
}

namespace ui_dashboard
{
    namespace
    {
        // 字号与行距。协议建议"字体大小:线宽 = 10:1"
        constexpr std::uint8_t kFontBig = 40;
        constexpr std::uint8_t kFontMid = 30;
        constexpr std::uint16_t kLineStep = 55;

        // 屏幕左下角起排布，逐行向上
        constexpr std::uint16_t kX = 60;
        constexpr std::uint16_t kY0 = 980;

        // 每拍发几个图层：每帧 60 字节 @115200 约 6 ms，所以每拍只发 1 个，
        // 节拍 20 Hz（chassis_task 每 50 ms 调一次）→ 20 帧/s < 30 Hz 上限，
        // 且帧间隔远大于发送时长，不会出现 HAL_BUSY。
        constexpr std::uint8_t kLinesPerTick = 1;
        constexpr std::uint8_t kLineCount = 6;

        std::atomic<bool> g_enabled{true};
        std::atomic<std::uint32_t> g_sent{0};
        std::atomic<std::uint32_t> g_dropped{0};
        bool g_created[kLineCount]{};
        bool g_cleared{false};
        std::uint8_t g_next{0};

        // ---- 无 printf 的定点格式化（避免在实时任务里拉入浮点 printf）----
        char* appendStr(char* p, const char* s)
        {
            while (*s != '\0')
                *p++ = *s++;
            return p;
        }

        char* appendUInt(char* p, std::uint32_t v)
        {
            char tmp[10];
            std::uint8_t n = 0;
            if (v == 0U)
            {
                *p++ = '0';
                return p;
            }
            while (v != 0U && n < sizeof(tmp))
            {
                tmp[n++] = static_cast<char>('0' + (v % 10U));
                v /= 10U;
            }
            while (n != 0U)
                *p++ = tmp[--n];
            return p;
        }

        /// 定点打印，保留 1 位小数；超范围打印 "--"
        char* appendFixed1(char* p, float value)
        {
            if (!(value > -100000.0f && value < 100000.0f))
                return appendStr(p, "--");
            const bool neg = value < 0.0f;
            if (neg)
                value = -value;
            const std::uint32_t scaled =
                static_cast<std::uint32_t>(value * 10.0f + 0.5f);
            if (neg)
                *p++ = '-';
            p = appendUInt(p, scaled / 10U);
            *p++ = '.';
            *p++ = static_cast<char>('0' + (scaled % 10U));
            return p;
        }

        void sendLine(std::uint8_t index, std::uint8_t layer, std::uint8_t color,
                      const char* name3, std::uint16_t y, std::uint8_t font,
                      const char* text)
        {
            // 首次用"增加"，之后用"修改"：同名同图层原地更新，不会叠字
            const std::uint8_t operate =
                g_created[index] ? ui::kModify : ui::kAdd;
            if (ui::drawText(layer, color, name3, kX, y, font, text, operate))
            {
                g_created[index] = true;
                g_sent.fetch_add(1U, std::memory_order_relaxed);
            }
            else
            {
                g_dropped.fetch_add(1U, std::memory_order_relaxed);
            }
        }

        void refreshLine(std::uint8_t index)
        {
            char buf[32];
            char* p = buf;

            switch (index)
            {
            case 0:   // 标题
                p = appendStr(p, "ZENITH");
                *p = '\0';
                sendLine(0, 0, ui::kWhite, "hdr", kY0 - 0 * kLineStep, kFontBig, buf);
                break;

            case 1:   // 超电
            {
                const auto cap = state::get<SuperCapState>();
                p = appendStr(p, cap.online ? "CAP ON " : "CAP OFF ");
                p = appendStr(p, "E:");
                p = appendUInt(p, cap.energy_pct);
                p = appendStr(p, "% V:");
                p = appendFixed1(p, cap.online ? cap.vbat_v : 0.0f);
                *p = '\0';
                sendLine(1, 1, cap.online ? ui::kGreen : ui::kOwn, "cap",
                         kY0 - 1 * kLineStep, kFontMid, buf);
                break;
            }

            case 2:   // 功率：裁判实测 / 本地目标
            {
                const auto ref = state::get<RefereeState>();
                const auto pl = state::get<PowerLimitState>();
                p = appendStr(p, "P:");
                if (ref.online)
                    p = appendUInt(p, static_cast<std::uint32_t>(
                                          ref.chassis_power_w + 0.5f));
                else
                    p = appendStr(p, "--");
                p = appendStr(p, "/");
                p = appendUInt(p, static_cast<std::uint32_t>(pl.p_target_w + 0.5f));
                p = appendStr(p, "W");
                *p = '\0';
                sendLine(2, 2, ui::kYellow, "pow", kY0 - 2 * kLineStep, kFontMid, buf);
                break;
            }

            case 3:   // 档位：常规 / 加速 / 登岛
            {
                if (island::onlineMask() != 0U)
                    p = appendStr(p, "MODE ISLAND");
                else if (supercap::boostEnabled())
                    p = appendStr(p, "MODE BOOST");
                else
                    p = appendStr(p, "MODE NORM");
                *p = '\0';
                sendLine(3, 3, ui::kPurple, "mod", kY0 - 3 * kLineStep, kFontMid, buf);
                break;
            }

            case 4:   // 缓冲能量 / 裁判上限
            {
                const auto ref = state::get<RefereeState>();
                p = appendStr(p, "BUF:");
                p = appendUInt(p, ref.online ? ref.buffer_energy_j : 0U);
                p = appendStr(p, "J REF:");
                p = appendUInt(p, ref.online ? ref.chassis_power_limit_w : 0U);
                p = appendStr(p, "W");
                *p = '\0';
                sendLine(4, 4, ui::kYellow, "buf", kY0 - 4 * kLineStep, kFontMid, buf);
                break;
            }

            case 5:   // 报警（只在异常时显示具体原因）
            default:
            {
                const auto ch = state::get<ChassisState>();
                const auto cap = state::get<SuperCapState>();
                const auto ref = state::get<RefereeState>();
                if (ch.fault_active)
                    p = appendStr(p, "SAFE");
                else if (!cap.online)
                    p = appendStr(p, "CAP OFF");
                else if (!ref.online)
                    p = appendStr(p, "REF OFF");
                else
                    p = appendStr(p, "OK");
                *p = '\0';
                sendLine(5, 5, ui::kOwn, "saf", kY0 - 5 * kLineStep, kFontMid, buf);
                break;
            }
            }
        }
    } // namespace

    void init()
    {
        // 只复位内部状态，**不在这里发帧**：此时还没切到阻塞模式，
        // 用 DMA 发第一帧若卡住 TIMEOUT，后面的发送会全部 BUSY。
        for (std::uint8_t i = 0; i < kLineCount; ++i)
            g_created[i] = false;
        g_next = 0;
        g_cleared = false;
    }

    namespace
    {
        // 清掉 0~5 层的残留图形（任务启动后的第一件事）
        void clearLayers()
        {
            for (std::uint8_t layer = 0; layer < kLineCount; ++layer)
                (void)ui::deleteLayer(layer);
            for (std::uint8_t i = 0; i < kLineCount; ++i)
                g_created[i] = false;
            g_next = 0;
            g_cleared = true;
        }

        // 独立任务：20 Hz 刷新，每拍 1 个图层，阻塞发送（约 5 ms）
        void uiThread(void* /*argument*/)
        {
            osDelay(500);   // 等裁判链路与状态先起来
            clearLayers();

            std::uint32_t fails = 0;
            for (;;)
            {
                if (g_enabled.load(std::memory_order_relaxed))
                {
                    const std::uint32_t before = ui::stats().fail;
                    refreshLine(g_next);
                    g_next = static_cast<std::uint8_t>((g_next + 1U) % kLineCount);
                    const bool ok = (ui::stats().fail == before);

                    if (ok)
                    {
                        fails = 0;
                    }
                    else if (++fails >= 10U)
                    {
                        // UART 状态机卡住（历史遗留的 BUSY_TX）：强制中止复位。
                        // 这会顺带清掉 RX 挂起，由 referee 的接收看门狗在 100 ms
                        // 内重新挂上，所以是安全的。
                        (void)HAL_UART_AbortTransmit(&huart1);
                        fails = 0;
                    }
                }
                osDelay(50);
            }
        }
    } // namespace

    bool startTask()
    {
        // 必须先切阻塞模式再起任务：阻塞发送不依赖 TX DMA 的完成中断
        // （实测该中断不触发，gState 会永久卡在 BUSY_TX）。
        ui::setBlocking(true);

        const osThreadAttr_t attr = {
            .name = "uiTask",
            .stack_size = 768 * 4,
            .priority = (osPriority_t) osPriorityLow,
        };
        const osThreadId_t id = osThreadNew(uiThread, nullptr, &attr);
        if (id == nullptr)
        {
            log_err("[ui] task create failed");
            return false;
        }
        log_inf("[ui] dashboard task started (20 Hz, 1 layer per tick)");
        return true;
    }

    void tick(std::uint32_t /*now_ms*/)
    {
        if (!g_enabled.load(std::memory_order_relaxed))
            return;

        for (std::uint8_t n = 0; n < kLinesPerTick; ++n)
        {
            refreshLine(g_next);
            g_next = static_cast<std::uint8_t>((g_next + 1U) % kLineCount);
        }
    }

    void selfTest()
    {
        (void)ui::drawText(9, ui::kYellow, "tst", 200, 700, 80, "ZENITH UI");
    }

    void setEnabled(bool on)
    {
        g_enabled.store(on, std::memory_order_relaxed);
    }

    bool enabled()
    {
        return g_enabled.load(std::memory_order_relaxed);
    }

    std::uint32_t sentFrames()
    {
        return g_sent.load(std::memory_order_relaxed);
    }

    std::uint32_t droppedFrames()
    {
        return g_dropped.load(std::memory_order_relaxed);
    }
} // namespace ui_dashboard
