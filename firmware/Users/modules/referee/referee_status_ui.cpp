#include "referee_status_ui.hpp"
#include "referee_ui.hpp"
#include "state.hpp"

#include <cstdio>

namespace referee_status_ui {
namespace {
bool g_enabled{};
std::uint32_t g_next_ms{};
std::uint8_t g_page{};
bool due(std::uint32_t now, std::uint32_t deadline) {
    return static_cast<std::int32_t>(now - deadline) >= 0;
}
bool sendPage(std::uint8_t page) {
    const auto cap = state::get<SuperCapState>();
    const auto power = state::get<PowerLimitState>();
    char text[31]{};
    if (page == 0) {
        std::snprintf(text, sizeof(text), "CAP %s E%u V%.1f",
                      cap.online ? (cap.available ? "ON" : "NA") : "OFF",
                      static_cast<unsigned>(cap.energy_pct),
                      static_cast<double>(cap.vbat_v));
        return referee_ui::drawText(6, cap.online ? 2 : 3, "cap", 40, 980, 24, text);
    }
    if (page == 1) {
        std::snprintf(text, sizeof(text), "P %u/%uW C%uW",
                      static_cast<unsigned>(cap.motor_power_w),
                      static_cast<unsigned>(power.p_target_w),
                      static_cast<unsigned>(cap.chassis_power_w));
        return referee_ui::drawText(6, power.was_limited ? 1 : 2, "pwr", 40, 940, 24, text);
    }
    std::snprintf(text, sizeof(text), "LIM %s S%.2f REF%.0f",
                  power.was_limited ? "ON" : "OK",
                  static_cast<double>(power.scale_factor),
                  static_cast<double>(power.p_ref_w));
    return referee_ui::drawText(6, power.was_limited ? 1 : 2, "lim", 40, 900, 24, text);
}
}
void init() { g_enabled = false; g_next_ms = 0; g_page = 0; }
void tick(std::uint32_t now_ms) {
    if (!g_enabled || !due(now_ms, g_next_ms)) return;
    if (sendPage(g_page)) {
        g_page = static_cast<std::uint8_t>((g_page + 1U) % 3U);
        g_next_ms = now_ms + 50U;
    }
}
void setEnabled(bool enabled_value) {
    g_enabled = enabled_value;
    if (!enabled_value) (void)referee_ui::deleteLayer(6);
}
bool enabled() { return g_enabled; }
}
