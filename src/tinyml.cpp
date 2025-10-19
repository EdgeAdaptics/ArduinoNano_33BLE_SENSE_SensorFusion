// ambient-sensorsfusion/src/tinyml.cpp
#include "tinyml.h"
#include "config.h"

uint8_t tinyml_scene_id() {
#if ENABLE_TINYML
  // TODO: integrate TFLM DS-CNN or keyword/wind detector here.
  // - Model invocation should be non-blocking and use static arenas.
  // - Consume audio features prepared in dsp.cpp or raw PDM frames.
  // - Return compact class ID (0..254), 255 for unknown.
  return 255;
#else
  return 255; // stub
#endif
}

void tinyml_tick_2hz() {
  // Reserved for future TinyML pipelines; must return quickly
}

