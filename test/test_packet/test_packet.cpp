#include <Arduino.h>
#include <unity.h>

#include "packet.h"

void setUp() {}
void tearDown() {}

void test_edge_packet_size_bytes() {
  TEST_ASSERT_EQUAL_UINT32(84, sizeof(EdgePacketV2));
}

void test_scale_u16_basic() {
  TEST_ASSERT_EQUAL_UINT16(200, scale_u16(4.0f, 50.0f));
}

void test_scale_u16_clamp_low() {
  TEST_ASSERT_EQUAL_UINT16(0, scale_u16(-1.0f, 100.0f));
}

void test_scale_u16_clamp_high() {
  TEST_ASSERT_EQUAL_UINT16(65535, scale_u16(100000.0f, 1.0f));
}

void test_scale_logpow_zero() {
  TEST_ASSERT_EQUAL_UINT16(0, scale_logpow(0.0f));
}

void test_scale_logpow_ordering() {
  uint16_t low = scale_logpow(1e2f);
  uint16_t mid = scale_logpow(1e4f);
  uint16_t high = scale_logpow(1e8f);
  TEST_ASSERT_TRUE(low < mid);
  TEST_ASSERT_TRUE(mid < high);
}

void test_scale_logpow_upper_bound() {
  uint16_t low = scale_logpow(1e4f);
  uint16_t high = scale_logpow(1e12f);
  TEST_ASSERT_TRUE(high >= low);
}

void setup() {
  delay(2000); // allow serial connection
  UNITY_BEGIN();
  RUN_TEST(test_edge_packet_size_bytes);
  RUN_TEST(test_scale_u16_basic);
  RUN_TEST(test_scale_u16_clamp_low);
  RUN_TEST(test_scale_u16_clamp_high);
  RUN_TEST(test_scale_logpow_zero);
  RUN_TEST(test_scale_logpow_ordering);
  RUN_TEST(test_scale_logpow_upper_bound);
  UNITY_END();
}

void loop() {}
