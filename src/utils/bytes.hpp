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

/// @brief Compile-time size of a buffer (C array, std::array or fixed-extent std::span).
template <class Buf> constexpr std::size_t extent_of = decltype(std::span(std::declval<Buf &>()))::extent;

/// @brief Element type of a buffer, without const/volatile.
template <class Buf>
using element_of = std::remove_cv_t<typename decltype(std::span(std::declval<Buf &>()))::element_type>;

template <class T, std::size_t Offset, std::size_t Bytes, class Buf> consteval void check_bounds() {
    // Offset and the bounds check count elements, and the compile-time path converts each element as one byte, so
    // anything other than unsigned bytes (e.g. signed char, uint32_t) would silently decode differently.
    static_assert(std::is_same_v<element_of<Buf>, uint8_t> || std::is_same_v<element_of<Buf>, unsigned char>,
                  "bytes:: needs a buffer of uint8_t (or unsigned char)");
    static_assert(extent_of<Buf> != std::dynamic_extent,
                  "bytes:: needs a buffer with a compile-time size (C array, std::array or std::span<T, N>)");
    static_assert(Offset + Bytes <= extent_of<Buf>, "bytes:: access runs past the end of the buffer");
}

/// @brief Portable byte-by-byte assembly, used in constant evaluation (memcpy is not allowed there).
template <class U, std::size_t Offset, std::size_t Bytes, bool BigEndian, class Span>
[[nodiscard]] constexpr U assemble(Span data) {
    U raw = 0;
    for (std::size_t i = 0; i < Bytes; i++) {
        const std::size_t shift = 8 * (BigEndian ? Bytes - 1 - i : i);
        raw |= static_cast<U>(static_cast<U>(data[Offset + i]) << shift);
    }
    return raw;
}

template <class T, std::size_t Offset, std::size_t Bytes, bool BigEndian, class Buf>
[[nodiscard]] constexpr T load(const Buf &buf) {
    check_bounds<T, Offset, Bytes, const Buf>();
    using U = same_size_uint<T>;

    const std::span data = std::span(buf);
    U raw = 0;
    if !consteval {
        // memcpy lets GCC emit one unaligned-safe load instead of a byte-by-byte shift chain
        std::memcpy(&raw, data.data() + Offset, Bytes);
        if constexpr (BigEndian) {
            raw = static_cast<U>(std::byteswap(raw) >> (8 * (sizeof(U) - Bytes)));
        }
    } else {
        raw = assemble<U, Offset, Bytes, BigEndian>(data);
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
    const U raw = std::bit_cast<U>(value);
    if !consteval {
        U out = raw;
        if constexpr (BigEndian) {
            out = std::byteswap(static_cast<U>(raw << (8 * (sizeof(U) - Bytes))));
        }
        std::memcpy(data.data() + Offset, &out, Bytes);
        return;
    }
    for (std::size_t i = 0; i < Bytes; i++) {
        const std::size_t shift = 8 * (BigEndian ? Bytes - 1 - i : i);
        data[Offset + i] = static_cast<uint8_t>(raw >> shift);
    }
}

} // namespace detail

/// @brief Read a little-endian value from buf[Offset .. Offset + Bytes).
/// @tparam T Type to read (integer, float, double or another trivially copyable 1/2/4/8-byte type, not bool).
/// Enums are copied bit for bit: the value is not checked against the enum's listed values.
/// @tparam Offset Byte offset of the value in buf
/// @tparam Bytes Number of bytes to read; less than sizeof(T) only for integers, and signed ones are sign-extended
/// @param buf Buffer with a compile-time size
template <detail::Codable T, std::size_t Offset, std::size_t Bytes = sizeof(T), class Buf>
    requires detail::ValidWidth<T, Bytes>
[[nodiscard]] constexpr T load_le(const Buf &buf) {
    return detail::load<T, Offset, Bytes, false>(buf);
}

/// @brief Read a big-endian value from buf[Offset .. Offset + Bytes). See load_le.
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
constexpr void store_le(Buf &buf, std::type_identity_t<T> value) {
    detail::store<T, Offset, Bytes, false>(buf, value);
}

/// @brief Write value big-endian into buf[Offset .. Offset + Bytes). See store_le.
template <detail::Codable T, std::size_t Offset, std::size_t Bytes = sizeof(T), class Buf>
    requires detail::ValidWidth<T, Bytes>
constexpr void store_be(Buf &buf, std::type_identity_t<T> value) {
    detail::store<T, Offset, Bytes, true>(buf, value);
}

} // namespace bytes
