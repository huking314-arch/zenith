#pragma once

#include <cstdint>

namespace referee_status_ui {
void init();
void tick(std::uint32_t now_ms);
void setEnabled(bool enabled);
[[nodiscard]] bool enabled();
}
