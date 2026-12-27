#include "NeoPixel.hpp"
#include <Arduino.h>
#include <algorithm>

// WS2812 timing. Every bit is a high pulse in a fixed period, and the pulse width encodes 0 or 1.
/// @brief High time of a 0 bit
static constexpr uint32_t T0H_NS = 300;
/// @brief High time of a 1 bit
static constexpr uint32_t T1H_NS = 800;
/// @brief Total time per bit
static constexpr uint32_t BIT_NS = 1250;
/// @brief Low time after a send before the strip latches the colors and accepts new ones
static constexpr uint32_t LATCH_US = 300;

/// @brief Convert nanoseconds to CPU cycles at the current clock speed
/// @param ns Nanoseconds
/// @return CPU cycles
static uint32_t ns_to_cycles(uint32_t ns) { return F_CPU_ACTUAL / 1000000 * ns / 1000; }

NeoPixel::NeoPixel(uint8_t pin, uint16_t numPixels) : pin_(pin), colors_(numPixels, 0) {}

void NeoPixel::begin() {
    pinMode(pin_, OUTPUT);
    digitalWrite(pin_, LOW);
    last_send_us_ = micros();

    std::fill(colors_.begin(), colors_.end(), 0);
    send();
    dirty_ = false;
}

void NeoPixel::set_pixel(uint16_t index, Color color) {
    if (index >= colors_.size()) {
        return;
    }

    auto scale = [](uint8_t channel) -> uint32_t { return channel * BRIGHTNESS / 255; };
    uint32_t packed = scale(color.g) << 16 | scale(color.r) << 8 | scale(color.b);
    if (colors_[index] == packed) {
        return;
    }

    colors_[index] = packed;
    dirty_ = true;
}

void NeoPixel::set_range(uint16_t first, uint16_t count, Color color) {
    for (uint16_t i = 0; i < count; i++) {
        set_pixel(first + i, color);
    }
}

void NeoPixel::show() {
    if (!dirty_) {
        return;
    }

    send();
    dirty_ = false;
}

void NeoPixel::send() {
    while (micros() - last_send_us_ < LATCH_US) {
    }

    const uint32_t t0h = ns_to_cycles(T0H_NS);
    const uint32_t t1h = ns_to_cycles(T1H_NS);
    const uint32_t bit_period = ns_to_cycles(BIT_NS);
    volatile uint32_t *set_reg = portSetRegister(pin_);
    volatile uint32_t *clear_reg = portClearRegister(pin_);
    const uint32_t mask = digitalPinToBitMask(pin_);

    // An interrupt mid-bit would stretch the pulse and corrupt the colors
    noInterrupts();
    for (uint32_t color : colors_) {
        for (int bit = 23; bit >= 0; bit--) {
            const uint32_t high_time = (color >> bit) & 1 ? t1h : t0h;
            const uint32_t start = ARM_DWT_CYCCNT;
            *set_reg = mask;
            while (ARM_DWT_CYCCNT - start < high_time) {
            }
            *clear_reg = mask;
            while (ARM_DWT_CYCCNT - start < bit_period) {
            }
        }
    }
    interrupts();

    last_send_us_ = micros();
}
