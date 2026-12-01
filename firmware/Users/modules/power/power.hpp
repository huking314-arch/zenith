#pragma once

// DM-MC02 PMOS outputs are current-limited: 5 A per 24 V rail, 2 A on 5 V.
// Never route chassis or arm main power through these rails. Firmware never
// enables them automatically; init() leaves every output off after GPIO setup.
namespace power {

void init();
void set24v1(bool enable);
void set24v2(bool enable);
void set5v(bool enable);
void disableAll();

// Report the enable output latch, not a measurement of rail voltage.
[[nodiscard]] bool is24v1Enabled();
[[nodiscard]] bool is24v2Enabled();
[[nodiscard]] bool is5vEnabled();

} // namespace power
