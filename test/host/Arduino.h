/// @file Arduino.h
/// @brief Minimal Arduino compatibility definitions for host unit tests.
/// @details GPIO and delay calls do nothing, millis() follows micros(),
/// micros() returns host_fake_micros, and serial output is written to standard output. With FW_SIMULATION defined, the
/// simulation provides micros() and takes the serial output.
#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#ifndef PI
/// @brief Ratio of a circle's circumference to its diameter.
#define PI 3.14159265358979323846
#endif

#ifndef HALF_PI
/// @brief A quarter turn in radians.
#define HALF_PI 1.57079632679489661923
#endif

/// @brief Arduino output pin mode placeholder.
constexpr int OUTPUT = 1;
/// @brief Arduino logic-high level.
constexpr int HIGH = 1;
/// @brief Arduino logic-low level.
constexpr int LOW = 0;
/// @brief Built-in LED pin number used by the host stub.
constexpr int LED_BUILTIN = 13;

/// @brief Clamp a value to an inclusive range.
/// @tparam T Comparable value type.
/// @param value Value to constrain.
/// @param minimum Inclusive lower bound.
/// @param maximum Inclusive upper bound.
/// @pre minimum must not exceed maximum.
/// @return The constrained value.
template <typename T> constexpr T constrain(T value, T minimum, T maximum) { return std::clamp(value, minimum, maximum); }

/// @brief Ignore the requested delay in milliseconds and return immediately.
inline void delay(unsigned long) {}
/// @brief Ignore the requested delay in microseconds and return immediately.
inline void delayMicroseconds(unsigned int) {}
/// @brief Ignore the pin number and mode without configuring hardware.
inline void pinMode(std::uint8_t, int) {}
/// @brief Ignore the pin number and output level without changing hardware.
inline void digitalWrite(std::uint8_t, int) {}
/// @brief Host cache operations are unnecessary for ordinary process memory.
inline void arm_dcache_flush_delete(const void *, std::uint32_t) {}
inline void arm_dcache_delete(const void *, std::uint32_t) {}

#ifdef FW_SIMULATION

// for a simulation, definitions will be provided externally

/// @brief Provide a time for simulation.
/// @return Current virtual time in micros.
uint32_t micros();

#else

/// @brief Time returned by micros(), in microseconds. Tests set this to simulate elapsed time.
inline uint32_t host_fake_micros = 0;

/// @brief Provide a test-controlled time value for host tests.
/// @return The current value of host_fake_micros, zero unless a test changes it.
inline uint32_t micros() { return host_fake_micros; }

#endif

/// @brief Provide the time in milliseconds.
/// @return micros() in milliseconds. It wraps when micros() does, about every 71 minutes, where the Teensy's doesn't.
inline unsigned long millis() { return micros() / 1000; }

/// @brief Expose the standard infinity check through the Arduino interface.
using std::isinf;
/// @brief Expose the standard NaN check through the Arduino interface.
using std::isnan;

/// @brief Minimal Print base required by the production system logger.
class Print {
  public:
    /// @brief Write one byte to the destination.
    /// @param value Byte to write.
    /// @return Number of bytes written.
    virtual size_t write(uint8_t value) = 0;

    /// @brief Write a byte buffer to the destination.
    /// @param buffer Bytes to write.
    /// @param size Number of bytes.
    /// @return Number of bytes written.
    virtual size_t write(const uint8_t *buffer, size_t size) = 0;
};

#ifdef FW_SIMULATION

/// @brief Take serial output. The simulation provides this too, and decides where it goes.
/// @param text Characters to write, not null-terminated.
/// @param length Number of characters.
void host_serial_write(const char *text, size_t length);

#else

/// @brief Write serial output to standard output.
/// @param text Characters to write, not null-terminated.
/// @param length Number of characters.
inline void host_serial_write(const char *text, size_t length) { std::fwrite(text, 1, length, stdout); }

#endif

/// @brief Minimal serial output stub that writes to host_serial_write().
class HardwareSerial {
  public:
    /// @brief Write text verbatim.
    /// @param text Null-terminated text to write.
    void print(const char *text) { host_serial_write(text, std::strlen(text)); }

    /// @brief Write text verbatim without interpreting format specifiers.
    /// @param text Null-terminated text to write.
    void printf(const char *text) { print(text); }

    /// @brief Write formatted text.
    /// @tparam Args Types of the formatting arguments.
    /// @param format Null-terminated printf format string.
    /// @param args Values matching the format specifiers.
    template <typename... Args> void printf(const char *format, Args... args) {
        const int length = std::snprintf(nullptr, 0, format, args...);
        if (length <= 0) {
            return;
        }
        std::string text(static_cast<size_t>(length), '\0');
        std::snprintf(text.data(), text.size() + 1, format, args...);
        host_serial_write(text.data(), text.size());
    }

    /// @brief Print a string followed by a newline.
    /// @param value String to print.
    void println(const char *value) { printf("%s\n", value); }

    /// @brief Print a character followed by a newline
    /// @param value Character to print
    void println(char value) { printf("%c\n", value); }

    /// @brief Print an integral type followed by a newline.
    /// @tparam T Integral type.
    /// @param value Integral value to print.
    template <std::integral T> void println(T value) {
        if constexpr (std::signed_integral<T>) {
            printf("%lld\n", static_cast<long long>(value));
        } else {
            printf("%llu\n", static_cast<unsigned long long>(value));
        }
    }

    /// @brief Print a floating-point value followed by a newline.
    /// @tparam T Floating-point type.
    /// @param value Floating-point value to print.
    template <std::floating_point T> void println(T value) { printf("%g\n", static_cast<double>(value)); }

    /// @brief Write a newline.
    void println() { print("\n"); }
};

/// @brief Default serial stub.
inline HardwareSerial Serial;
/// @brief Serial port 1 stub.
inline HardwareSerial Serial1;
/// @brief Serial port 2 stub.
inline HardwareSerial Serial2;
/// @brief Serial port 3 stub.
inline HardwareSerial Serial3;
/// @brief Serial port 4 stub.
inline HardwareSerial Serial4;
/// @brief Serial port 5 stub.
inline HardwareSerial Serial5;
/// @brief Serial port 6 stub.
inline HardwareSerial Serial6;
/// @brief Serial port 7 stub.
inline HardwareSerial Serial7;
/// @brief Serial port 8 stub.
inline HardwareSerial Serial8;
