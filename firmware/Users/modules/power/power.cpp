#include "power.hpp"
#include "main.h"

namespace power {

void init() { disableAll(); }

void set24v1(bool enable) {
    HAL_GPIO_WritePin(PWR_24V_1_EN_GPIO_Port, PWR_24V_1_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void set24v2(bool enable) {
    HAL_GPIO_WritePin(PWR_24V_2_EN_GPIO_Port, PWR_24V_2_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void set5v(bool enable) {
    HAL_GPIO_WritePin(PWR_5V_EN_GPIO_Port, PWR_5V_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void disableAll() {
    set24v1(false);
    set24v2(false);
    set5v(false);
}

bool is24v1Enabled() { return (PWR_24V_1_EN_GPIO_Port->ODR & PWR_24V_1_EN_Pin) != 0; }
bool is24v2Enabled() { return (PWR_24V_2_EN_GPIO_Port->ODR & PWR_24V_2_EN_Pin) != 0; }
bool is5vEnabled() { return (PWR_5V_EN_GPIO_Port->ODR & PWR_5V_EN_Pin) != 0; }

} // namespace power
