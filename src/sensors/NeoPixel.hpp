#pragma once

#include <stdint.h>
#include <vector>

/// @brief WS2812 strip driver
class NeoPixel {
  public:
    /// @brief An RGB color
    struct Color {
        /// @brief Red channel, 0-255
        uint8_t r;
        /// @brief Green channel, 0-255
        uint8_t g;
        /// @brief Blue channel, 0-255
        uint8_t b;
    };

    /// @brief Constructor. Call begin() before use.
    /// @param pin Data pin
    /// @param numPixels Pixel count
    NeoPixel(uint8_t pin, uint16_t numPixels);

    /// @brief Initialize the strip, all pixels off
    void begin();

    /// @brief Pixel count
    /// @return Pixel count
    uint16_t num_pixels() const { return static_cast<uint16_t>(colors_.size()); }

    /// @brief Stage one pixel's color. Call show() to send.
    /// @param index Pixel index, 0 nearest DIN
    /// @param color The color to show
    void set_pixel(uint16_t index, Color color);

    /// @brief Stage a color for a run of pixels. Call show() to send.
    /// @param first First pixel index
    /// @param count Number of pixels
    /// @param color The color to show
    void set_range(uint16_t first, uint16_t count, Color color);

    /// @brief Send staged colors. No-op if nothing changed, since a write blocks interrupts.
    void show();

  private:
    /// @brief Global brightness, 0-255
    static constexpr uint8_t BRIGHTNESS = 32;

    /// @brief Write every staged color to the strip. Blocks interrupts for 30 us per pixel.
    void send();

    /// @brief Data pin
    uint8_t pin_;

    /// @brief Staged color per pixel, brightness applied, packed as 0xGGRRBB (the order the strip expects)
    std::vector<uint32_t> colors_;

    /// @brief Whether staged colors differ from the strip
    bool dirty_ = false;

    /// @brief When the last send finished, in micros()
    uint32_t last_send_us_ = 0;
};
