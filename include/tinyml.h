// ambient-sensorsfusion/include/tinyml.h
#pragma once
#include <Arduino.h>

// Returns a scene classification ID.
// Default stub returns 255 (unknown).
uint8_t tinyml_scene_id();

// Optional hook to run/update TinyML pipeline if enabled.
void tinyml_tick_2hz();

