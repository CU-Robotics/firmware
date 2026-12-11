#include <array>
#include <bit>

#include <Arduino.h>
#include <unity.h>

#include "utils/bytes.hpp"
#include "utils/vector_math.hpp"
#include "utils/wrapping.hpp"

// Wrap tests

void test_wrap_basic() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, Utils::wrap(5.0f, 0.0f, 10.0f));
}

void test_wrap_at_max_clamps_to_min() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, Utils::wrap(10.0f, 0.0f, 10.0f));
}

void test_wrap_above_max() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, Utils::wrap(11.0f, 0.0f, 10.0f));
}

void test_wrap_below_min() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.0f, Utils::wrap(-1.0f, 0.0f, 10.0f));
}

void test_wrap_angle_zero() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, Utils::wrap(0.0f, 0.0f, 2.0f * M_PI));
}

void test_wrap_angle_full_rotation() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, Utils::wrap(2.0f * M_PI, 0.0f, 2.0f * M_PI));
}

void test_wrap_angle_negative() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f * M_PI, Utils::wrap(1.5f * M_PI, 0.0f, 2.0f * M_PI));
}

void test_wrap_negative_range() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -M_PI + 0.1f, Utils::wrap(M_PI + 0.1f, -M_PI, M_PI));
}

// Matrix math tests

void test_determinant_3x3() {
    float mat[3][3] = {
        {6, 4, 2},
        {7, 1, 1},
        {9, 2, 0}
    };

    float result = Utils::determinantOfMatrix(mat);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 34.0f, result);
}

void test_rotate_vector_3d() {
    float unitVec[3] = {0.0f, 0.0f, 1.0f};
    float input[3] = {6.0f, 7.0f, 9.0f};
    float output[3];

    float theta = PI / 2.0f;

    Utils::rotateVector3D(unitVec, input, theta, output);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -7.0f, output[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f,  6.0f, output[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f,  9.0f, output[2]);
}

void test_solve_system_not_unique() {
    float coeff[3][4] = {
        {67.0f, 67.0f, 67.0f, 67.0f},
        {67.0f, 67.0f, 67.0f, 67.0f},
        {67.0f, 67.0f, 67.0f, 67.0f}
    };
    float output[3];

    Utils::solveSystem(coeff, output);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, output[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, output[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, output[2]);
}

void test_solve_system_unique_solution() {
    float coeff[3][4] = {
        {6.0f, 7.0f, 9.0f, 1.0f},
        {6.0f, 0.0f, 0.0f, 5.0f},
        {6.0f, 7.0f, 6.0f, 7.0f}
    };
    float output[3];

    Utils::solveSystem(coeff, output);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  5.0f/6.0f, output[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  2.0f,      output[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f,      output[2]);
}

// Byte load/store tests

// constexpr checks: these fail the build, not the test run
constexpr uint8_t kLe[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x88};
static_assert(bytes::load_le<uint16_t, 0>(kLe) == 0x0201);
static_assert(bytes::load_be<uint16_t, 0>(kLe) == 0x0102);
static_assert(bytes::load_le<uint32_t, 4>(kLe) == 0x88070605u);
static_assert(bytes::load_le<uint64_t, 0>(kLe) == 0x8807060504030201ull);
static_assert(bytes::load_le<int32_t, 4>(kLe) == static_cast<int32_t>(0x88070605u));
static_assert(bytes::load_le<uint32_t, 5, 3>(kLe) == 0x880706u);
static_assert(bytes::load_le<int64_t, 5, 3>(kLe) == -0x77F8FA);

// constexpr stores exercise the portable byte-by-byte path (runtime uses memcpy on little-endian hosts)
constexpr std::array<uint8_t, 8> store_at_compile_time() {
    std::array<uint8_t, 8> buf{};
    bytes::store_le<uint16_t, 0>(buf, 0xBEEF);
    bytes::store_be<uint16_t, 2>(buf, 0xCAFE);
    bytes::store_le<uint32_t, 4, 3>(buf, 0x00ABCDEF);
    return buf;
}
static_assert(store_at_compile_time() == std::array<uint8_t, 8>{0xEF, 0xBE, 0xCA, 0xFE, 0xEF, 0xCD, 0xAB, 0x00});
static_assert(bytes::load_le<float, 0>(std::array<uint8_t, 4>{0x00, 0x00, 0x80, 0x3F}) == 1.0f);

void test_bytes_load_float_le() {
    const float expected = -12.375f;
    uint8_t buf[8] = {0};
    const uint32_t raw = std::bit_cast<uint32_t>(expected);
    buf[4] = raw & 0xFF;
    buf[5] = (raw >> 8) & 0xFF;
    buf[6] = (raw >> 16) & 0xFF;
    buf[7] = raw >> 24;
    TEST_ASSERT_EQUAL_FLOAT(expected, (bytes::load_le<float, 4>(buf)));
}

void test_bytes_store_float_le_roundtrip() {
    uint8_t buf[8] = {0};
    bytes::store_le<float, 1>(buf, 3.5f);
    TEST_ASSERT_EQUAL_FLOAT(3.5f, (bytes::load_le<float, 1>(buf)));
    TEST_ASSERT_EQUAL_UINT8(0, buf[0]);
    TEST_ASSERT_EQUAL_UINT8(0, buf[5]);
}

void test_bytes_store_le_byte_order() {
    uint8_t buf[4] = {0};
    bytes::store_le<uint32_t, 0>(buf, 0x11223344u);
    const uint8_t expected[4] = {0x44, 0x33, 0x22, 0x11};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 4);
}

void test_bytes_store_be_byte_order() {
    uint8_t buf[4] = {0};
    bytes::store_be<int16_t, 2>(buf, static_cast<int16_t>(-2)); // 0xFFFE
    const uint8_t expected[4] = {0x00, 0x00, 0xFF, 0xFE};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 4);
}

void test_bytes_load_be_signed() {
    const uint8_t buf[2] = {0xFF, 0x38}; // -200
    TEST_ASSERT_EQUAL_INT16(-200, (bytes::load_be<int16_t, 0>(buf)));
}

void test_bytes_narrow_be() {
    uint8_t buf[4] = {0};
    bytes::store_be<uint32_t, 1, 3>(buf, 0xAABBCCDDu);
    const uint8_t expected[4] = {0x00, 0xBB, 0xCC, 0xDD};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 4);
    TEST_ASSERT_EQUAL_HEX32(0xBBCCDD, (bytes::load_be<uint32_t, 1, 3>(buf)));
}

void test_bytes_narrow_store_writes_low_bytes_only() {
    uint8_t buf[8] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
    bytes::store_le<uint32_t, 5, 3>(buf, 0xDDCCBBAAu);
    const uint8_t expected[8] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xBB, 0xCC};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 8);
}

void test_bytes_narrow_signed_load_sign_extends() {
    // 56-bit -1000 in bytes 1..7
    uint8_t buf[8] = {0x92, 0x18, 0xFC, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_INT64(-1000, (bytes::load_le<int64_t, 1, 7>(buf)));
    // positive values are not extended
    uint8_t pos[8] = {0x00, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00};
    TEST_ASSERT_EQUAL_INT64(1000, (bytes::load_le<int64_t, 1, 7>(pos)));
}

void test_bytes_fixed_span() {
    uint8_t storage[8] = {0};
    std::span<uint8_t, 8> buf(storage);
    bytes::store_le<int32_t, 4>(buf, -5);
    TEST_ASSERT_EQUAL_INT32(-5, (bytes::load_le<int32_t, 4>(buf)));
    TEST_ASSERT_EQUAL_INT32(-5, (bytes::load_le<int32_t, 4>(storage)));
}

void test_bytes_double_roundtrip() {
    uint8_t buf[8] = {0};
    bytes::store_le<double, 0>(buf, -1234.5678);
    TEST_ASSERT_EQUAL_HEX64(std::bit_cast<uint64_t>(-1234.5678), (bytes::load_le<uint64_t, 0>(buf)));
    TEST_ASSERT_TRUE((bytes::load_le<double, 0>(buf) == -1234.5678)); // Unity is built without double support
}

void test_bytes_uint64_byte_order() {
    uint8_t buf[8] = {0};
    bytes::store_le<uint64_t, 0>(buf, 0x0102030405060708ull);
    const uint8_t expected_le[8] = {0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected_le, buf, 8);
    bytes::store_be<uint64_t, 0>(buf, 0x0102030405060708ull);
    const uint8_t expected_be[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected_be, buf, 8);
}

void test_bytes_signed_le_negative() {
    const uint8_t buf[4] = {0x38, 0xFF, 0xFE, 0xFF}; // int16 -200, then int16 -2
    TEST_ASSERT_EQUAL_INT16(-200, (bytes::load_le<int16_t, 0>(buf)));
    TEST_ASSERT_EQUAL_INT16(-2, (bytes::load_le<int16_t, 2>(buf)));
}

void test_bytes_narrow_unsigned_not_sign_extended() {
    const uint8_t buf[3] = {0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_HEX32(0x00FFFFFF, (bytes::load_le<uint32_t, 0, 3>(buf)));
    TEST_ASSERT_EQUAL_INT32(-1, (bytes::load_le<int32_t, 0, 3>(buf)));
}

void test_bytes_enum() {
    enum class Mode : uint8_t { A = 1, B = 0xC3 };
    uint8_t buf[2] = {0};
    bytes::store_le<Mode, 1>(buf, Mode::B);
    TEST_ASSERT_EQUAL_HEX8(0xC3, buf[1]);
    TEST_ASSERT_TRUE((bytes::load_le<Mode, 1>(buf) == Mode::B));
}

void test_bytes_store_does_not_touch_neighbours() {
    uint8_t buf[8] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11};
    bytes::store_be<float, 2>(buf, 0.0f);
    const uint8_t expected[8] = {0x11, 0x11, 0x00, 0x00, 0x00, 0x00, 0x11, 0x11};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 8);
}

void setup() {
    delay(2000);

    UNITY_BEGIN();

    // Wrap tests
    RUN_TEST(test_wrap_basic);
    RUN_TEST(test_wrap_at_max_clamps_to_min);
    RUN_TEST(test_wrap_above_max);
    RUN_TEST(test_wrap_below_min);
    RUN_TEST(test_wrap_angle_zero);
    RUN_TEST(test_wrap_angle_full_rotation);
    RUN_TEST(test_wrap_angle_negative);
    RUN_TEST(test_wrap_negative_range);

    // Matrix Math tests
    RUN_TEST(test_determinant_3x3);
    RUN_TEST(test_rotate_vector_3d);
    RUN_TEST(test_solve_system_not_unique);
    RUN_TEST(test_solve_system_unique_solution);

    // Byte load/store tests
    RUN_TEST(test_bytes_load_float_le);
    RUN_TEST(test_bytes_store_float_le_roundtrip);
    RUN_TEST(test_bytes_store_le_byte_order);
    RUN_TEST(test_bytes_store_be_byte_order);
    RUN_TEST(test_bytes_load_be_signed);
    RUN_TEST(test_bytes_narrow_be);
    RUN_TEST(test_bytes_narrow_store_writes_low_bytes_only);
    RUN_TEST(test_bytes_narrow_signed_load_sign_extends);
    RUN_TEST(test_bytes_fixed_span);
    RUN_TEST(test_bytes_double_roundtrip);
    RUN_TEST(test_bytes_uint64_byte_order);
    RUN_TEST(test_bytes_signed_le_negative);
    RUN_TEST(test_bytes_narrow_unsigned_not_sign_extended);
    RUN_TEST(test_bytes_enum);
    RUN_TEST(test_bytes_store_does_not_touch_neighbours);
    UNITY_END();
}

void loop() {} // Linker Won't like if we don't have this (only for files with Arduino)