#include "watermark.h"

#include <Arduino.h>

// 256-bit watermark derived from SHA-256("edgeAdaptics|ambient-sensorsfusion|v1.0.0")
// This resides in a dedicated section so post-build tooling can confirm firmware origin.
__attribute__((used, section(".edge_watermark")))
static const uint8_t kEdgeWatermark[32] = {
    0x5e, 0xe1, 0xaf, 0x43, 0x19, 0x02, 0x7d, 0x35,
    0xb8, 0x42, 0x6a, 0xdf, 0x81, 0x9c, 0x54, 0x11,
    0x28, 0xf3, 0x6d, 0xe6, 0x97, 0x4a, 0xba, 0x21,
    0x66, 0xcc, 0x12, 0x44, 0x3f, 0x98, 0x7b, 0xa6,
};

const uint8_t* watermark_bytes() {
  return kEdgeWatermark;
}

size_t watermark_length() {
  return sizeof(kEdgeWatermark);
}

void watermark_touch() {
  // Prevent linker/optimizer from stripping the watermark.
  asm volatile("" :: "r"(kEdgeWatermark) : "memory");
}

