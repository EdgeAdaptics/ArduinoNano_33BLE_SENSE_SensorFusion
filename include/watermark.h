#pragma once

#include <Arduino.h>

// Provides a build watermark that can be verified post-build without
// impacting runtime behaviour.
const uint8_t* watermark_bytes();
size_t watermark_length();
void watermark_touch();

