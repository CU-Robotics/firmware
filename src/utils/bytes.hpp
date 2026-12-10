#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>

/// @brief Read and write fixed-width values at fixed offsets in byte buffers (CAN frames, serial packets).
///
/// These replace pointer casts like `*(float *)&buf[4]` (undefined behavior, and can fault on the Cortex-M7 when
/// misaligned), byte-by-byte copies like `*((uint8_t *)&x + 1)`, and hand-written shift chains.
///
/// The offset is a template argument and the buffer must have a size known at compile time (a C array,
/// std::array or fixed-extent std::span), so reading or writing past the end is a compile error.
///
/// Usage:
///   float pos = bytes::load_le<float, 0>(msg.buf);          // 4 bytes at buf[0..3], little-endian
///   int16_t rpm = bytes::load_be<int16_t, 2>(msg.buf);      // 2 bytes at buf[2..3], big-endian
///   int64_t a = bytes::load_le<int64_t, 1, 7>(msg.buf);     // 7 bytes at buf[1..7], sign-extended
///   bytes::store_le<uint32_t, 5, 3>(buf, duration);         // low 3 bytes of duration into buf[5..7]
///
/// GCC folds these to a single (unaligned-safe) load or store at -O2.
namespace bytes {

// The fast path copies bytes straight into a native integer, which is only correct on a little-endian CPU. The Teensy
// (Cortex-M7) and every host we build tests on are little-endian. This is about the CPU, not the data: big-endian
// data is handled by load_be/store_be on any CPU.
static_assert(std::endian::native == std::endian::little, "bytes:: assumes a little-endian CPU");

namespace detail {

/// @brief Unsigned integer type with the same size as T (only used for 1, 2, 4 and 8-byte T).
template <class T>
using same_size_uint = std::conditional_t<
    sizeof(T) == 1, uint8_t,
    std::conditional_t<sizeof(T) == 2, uint16_t, std::conditional_t<sizeof(T) == 4, uint32_t, uint64_t>>>;

/// @brief Types that can be loaded from or stored to bytes: trivially copyable and 1, 2, 4 or 8 bytes wide.
/// @note bool is excluded: loading a wire byte other than 0 or 1 into a bool is undefined behavior. Load a uint8_t
/// and compare it instead.
template <class T>
concept Codable = std::is_trivially_copyable_v<T> && !std::is_same_v<std::remove_cv_t<T>, bool> &&
                  (sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4 || sizeof(T) == 8);

/// @brief Fewer bytes than sizeof(T) is only allowed for integers (e.g. 24-bit or 56-bit fields).
template <class T, std::size_t Bytes>
concept ValidWidth = Bytes >= 1 && Bytes <= sizeof(T) && (Bytes == sizeof(T) || std::is_integral_v<T>);

/// @brief The std::span type a buffer converts to (C array, std::array or std::span), for its size and element type.
template <class Buf> using span_of = decltype(std::span(std::declval<Buf &>()));

template <class T, std::size_t Offset, std::size_t Bytes, class Buf> consteval void check_bounds() {
    // Offset and the bounds check count elements, and the compile-time path converts each element as one byte, so
    // anything other than unsigned bytes (e.g. signed char, uint32_t) would silently decode differently.
    using Element = std::remove_cv_t<typename span_of<Buf>::element_type>;
    static_assert(std::is_same_v<Element, uint8_t> || std::is_same_v<Element, unsigned char>,
                  "bytes:: needs a buffer of uint8_t (or unsigned char)");
    static_assert(span_of<Buf>::extent != std::dynamic_extent,
                  "bytes:: needs a buffer with a compile-time size (C array, std::array or std::span<T, N>)");
    static_assert(Offset + Bytes <= span_of<Buf>::extent, "bytes:: access runs past the end of the buffer");
}

// assemble and scatter are the portable byte-by-byte versions of load and store, used in constant evaluation because
// memcpy is not allowed there. At runtime, load and store use memcpy instead.

/// @brief Combine data[Offset .. Offset + Bytes) into an integer.
template <class U, std::size_t Offset, std::size_t Bytes, bool BigEndian, class Span>
[[nodiscard]] constexpr U assemble(Span data) {
    U raw = 0;
    for (std::size_t i = 0; i < Bytes; i++) {
        const std::size_t shift = 8 * (BigEndian ? Bytes - 1 - i : i);
        raw |= static_cast<U>(static_cast<U>(data[Offset + i]) << shift);
    }
    return raw;
}

/// @brief Split the low Bytes bytes of an integer into data[Offset .. Offset + Bytes).
template <class U, std::size_t Offset, std::size_t Bytes, bool BigEndian, class Span>
constexpr void scatter(Span data, U raw) {
    for (std::size_t i = 0; i < Bytes; i++) {
        const std::size_t shift = 8 * (BigEndian ? Bytes - 1 - i : i);
        data[Offset + i] = static_cast<uint8_t>(raw >> shift);
    }
}

template <class T, std::size_t Offset, std::size_t Bytes, bool BigEndian, class Buf>
[[nodiscard]] constexpr T load(const Buf &buf) {
    check_bounds<T, Offset, Bytes, const Buf>();
    using U = same_size_uint<T>;

    const std::span data = std::span(buf);
    U raw = 0;
    if consteval {
        raw = assemble<U, Offset, Bytes, BigEndian>(data);
    } else {
        // memcpy lets GCC emit one unaligned-safe load instead of a byte-by-byte shift chain
        std::memcpy(&raw, data.data() + Offset, Bytes);
        if constexpr (BigEndian) {
            raw = static_cast<U>(std::byteswap(raw) >> (8 * (sizeof(U) - Bytes)));
        }
    }

    // sign-extend narrow signed fields (e.g. a 56-bit angle into int64_t)
    if constexpr (std::is_signed_v<T> && Bytes < sizeof(T)) {
        const U sign_bit = U{1} << (8 * Bytes - 1);
        raw = static_cast<U>((raw ^ sign_bit) - sign_bit);
    }

    return std::bit_cast<T>(raw);
}

template <class T, std::size_t Offset, std::size_t Bytes, bool BigEndian, class Buf>
constexpr void store(Buf &buf, T value) {
    check_bounds<T, Offset, Bytes, Buf>();
    using U = same_size_uint<T>;

    const std::span data = std::span(buf);
    U raw = std::bit_cast<U>(value);
    if consteval {
        scatter<U, Offset, Bytes, BigEndian>(data, raw);
    } else {
        // memcpy lets GCC emit one unaligned-safe store instead of byte-by-byte stores
        if constexpr (BigEndian) {
            raw = std::byteswap(static_cast<U>(raw << (8 * (sizeof(U) - Bytes))));
        }
        std::memcpy(data.data() + Offset, &raw, Bytes);
    }
}

} // namespace detail

/// @brief Read a little-endian value from buf[Offset .. Offset + Bytes).
/// @tparam T Type to read (integer, float, double or another trivially copyable 1/2/4/8-byte type, not bool).
/// Enums are copied bit for bit: the value is not checked against the enum's listed values.
/// @tparam Offset Byte offset of the value in buf
/// @tparam Bytes Number of bytes to read; less than sizeof(T) only for integers, and signed ones are sign-extended
/// @param buf Buffer with a compile-time size
/// @return The decoded value
template <detail::Codable T, std::size_t Offset, std::size_t Bytes = sizeof(T), class Buf>
    requires detail::ValidWidth<T, Bytes>
[[nodiscard]] constexpr T load_le(const Buf &buf) {
    return detail::load<T, Offset, Bytes, false>(buf);
}

/// @brief Read a big-endian value from buf[Offset .. Offset + Bytes). See load_le.
/// @tparam T Type to read
/// @tparam Offset Byte offset of the value in buf
/// @tparam Bytes Number of bytes to read
/// @param buf Buffer with a compile-time size
/// @return The decoded value
template <detail::Codable T, std::size_t Offset, std::size_t Bytes = sizeof(T), class Buf>
    requires detail::ValidWidth<T, Bytes>
[[nodiscard]] constexpr T load_be(const Buf &buf) {
    return detail::load<T, Offset, Bytes, true>(buf);
}

/// @brief Write value little-endian into buf[Offset .. Offset + Bytes).
/// @tparam T Type to write (integer, float, double or another trivially copyable 1/2/4/8-byte type, not bool)
/// @tparam Offset Byte offset of the value in buf
/// @tparam Bytes Number of bytes to write; less than sizeof(T) only for integers, and writes the low bytes
/// @param buf Buffer with a compile-time size
/// @param value Value to write
template <detail::Codable T, std::size_t Offset, std::size_t Bytes = sizeof(T), class Buf>
    requires detail::ValidWidth<T, Bytes>
constexpr void store_le(Buf &buf, T value) {
    detail::store<T, Offset, Bytes, false>(buf, value);
}

/// @brief Write value big-endian into buf[Offset .. Offset + Bytes). See store_le.
/// @tparam T Type to write
/// @tparam Offset Byte offset of the value in buf
/// @tparam Bytes Number of bytes to write
/// @param buf Buffer with a compile-time size
/// @param value Value to write
template <detail::Codable T, std::size_t Offset, std::size_t Bytes = sizeof(T), class Buf>
    requires detail::ValidWidth<T, Bytes>
constexpr void store_be(Buf &buf, T value) {
    detail::store<T, Offset, Bytes, true>(buf, value);
}

} // namespace bytes
