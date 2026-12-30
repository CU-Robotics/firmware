#pragma once
#include "source.hpp"

/// @brief Interface for any encoder that provides angular value.
class EncoderSource {
  public:
    /// @brief Use derived destructor.
    virtual ~EncoderSource() = default;
    /// @brief Get angle of the last read function.
    /// @return Read angle (radians).
    virtual float get_angle() const = 0;
    /// @brief Whether the last read function got a good reading.
    /// @return False if get_angle() is an old or untrustworthy value. Always true for encoders that can't tell.
    virtual bool is_last_read_valid() const { return true; }
};

template <> inline constexpr bool is_source_v<EncoderSource> = true;