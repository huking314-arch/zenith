#ifndef INC_4PI_BUZZER_HPP
#define INC_4PI_BUZZER_HPP

#include <cstdint>
#include <main.h>

class Buzzer
{
public:
    /**
     * @brief Initialize Buzzer with HAL timer handle and PWM channel
     * @param tim_handle Pointer to TIM_HandleTypeDef
     * @param tim_channel PWM channel, e.g. TIM_CHANNEL_1
     */
    Buzzer(TIM_HandleTypeDef* tim_handle, uint32_t tim_channel);

    /**
     * @brief Destructor
     */
    ~Buzzer();

    /**
     * @brief Start buzzer with specified tone and duration
     * @param tone Tone frequency level (1-7)
     * @param duration Duration in milliseconds
     */
    void start(uint8_t tone, uint32_t duration);

    /**
     * @brief Stop buzzer immediately
     */
    void stop();

    /**
     * @brief Set buzzer frequency by tone level
     * @param tone Tone level (1-7), higher value = higher frequency
     */
    void setTone(uint8_t tone);

    /**
     * @brief Get the current state of buzzer
     * @return true if buzzer is running, false otherwise
     */
    bool isRunning() const;

    /**
     * @brief Update buzzer status (call in timer interrupt or main loop)
     * @param elapsed_ms Time elapsed in milliseconds since last call
     */
    void update(uint32_t elapsed_ms);

private:
    TIM_HandleTypeDef* m_handle;
    uint32_t m_tim_channel;
    uint32_t m_remaining_time;
    bool m_is_running;
    uint8_t m_current_tone;
    uint32_t m_tim_clock;

    // Predefined frequencies for tones (Hz)
    static constexpr uint32_t TONE_FREQUENCIES[8] = {
        0, // tone 0: off
        262, // tone 1: C4
        294, // tone 2: D4
        330, // tone 3: E4
        349, // tone 4: F4
        392, // tone 5: G4
        440, // tone 6: A4
        494 // tone 7: B4
    };

    /**
     * @brief Set PWM frequency for the timer
     * @param frequency Desired frequency in Hz
     */
    void setPwmFrequency(uint32_t frequency) const;
};

#endif //INC_4PI_BUZZER_HPP
