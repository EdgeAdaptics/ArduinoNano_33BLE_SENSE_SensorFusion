// ambient-sensorsfusion/include/config.h
#pragma once

#include <Arduino.h>

// Application identifiers
#ifndef APP_NAME
#define APP_NAME "ambient-sensorsfusion"
#endif

#ifndef APP_VERSION
#define APP_VERSION "1.0.0"
#endif

// Serial
#ifndef SERIAL_BAUD
#define SERIAL_BAUD 115200
#endif

// Cadence
#ifndef FEATURE_HZ
#define FEATURE_HZ 2    // packets per second
#endif

#ifndef DSP_HZ
#define DSP_HZ 10       // internal DSP update rate (Hz)
#endif

// PDM audio configuration
#ifndef PDM_SAMPLE_RATE
#define PDM_SAMPLE_RATE 16000
#endif

#ifndef PDM_CHANNELS
#define PDM_CHANNELS 1  // mono
#endif

// EMA smoothing factors (0..1), larger = faster response
#define ALPHA_LUX       0.10f
#define ALPHA_TEMP      0.10f
#define ALPHA_RH        0.10f
#define ALPHA_PRESS     0.05f
#define ALPHA_IMU_RMS   0.15f
#define ALPHA_SND       0.20f
#define ALPHA_ZCR       0.25f
#define ALPHA_BAND      0.15f

// Sensor value clamps (engineering units)
#define LUX_MIN     0.0f
#define LUX_MAX     2000.0f
#define TEMP_MIN_C -10.0f
#define TEMP_MAX_C  60.0f
#define RH_MIN       0.0f
#define RH_MAX     100.0f
#define PRESS_MIN  850.0f  // hPa
#define PRESS_MAX 1100.0f  // hPa

// Goertzel parameters
#ifndef GOERTZEL_N
#define GOERTZEL_N 512    // window length for Goertzel (power-of-two recommended)
#endif

static constexpr float GOERTZEL_BANDS[8] = {
  125.0f, 250.0f, 500.0f, 1000.0f, 2000.0f, 3000.0f, 5000.0f, 8000.0f
};

// Log-power scaling parameter for scale_logpow
#ifndef LOGPOW_K
#define LOGPOW_K 0.001f   // maps power magnitudes to useful u16 range
#endif

// Audio feature scaling
#ifndef SND_RMS_SCALE
#define SND_RMS_SCALE 8.0f   // scales abs-average to ~u16 range; tune as needed
#endif

#ifndef ZCR_MAX_NORM
#define ZCR_MAX_NORM 0.5f    // theoretical max zero-crossing rate fraction
#endif

// Pressure trend detection
#ifndef PRESS_TREND_WINDOW_SEC
#define PRESS_TREND_WINDOW_SEC 600  // 10 minutes
#endif

#ifndef PRESS_TREND_BUCKET_SEC
#define PRESS_TREND_BUCKET_SEC 5    // decimation bucket for trend ring
#endif

#ifndef PRESS_DROP_HPA_THRESHOLD
#define PRESS_DROP_HPA_THRESHOLD 3.0f  // storm trend threshold
#endif

// Minimum number of pressure buckets before trend is considered valid
#ifndef PRESS_TREND_WARM_BUCKETS
#define PRESS_TREND_WARM_BUCKETS 12   // ~60s with 5s buckets
#endif

// Compile-time feature toggles (defaults; can be overridden via build_flags)
#ifndef ENABLE_JSON_DEBUG
#define ENABLE_JSON_DEBUG 0
#endif

#ifndef ENABLE_TINYML
#define ENABLE_TINYML 0
#endif

#ifndef EXTENDED_FEATURES
#define EXTENDED_FEATURES 1   // enable extra DSP features for richer host processing
#endif

// Utility constants
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// LED heartbeat period (ms)
#ifndef HEARTBEAT_MS
#define HEARTBEAT_MS 1000
#endif

// Bump / tremor thresholds
#ifndef IMU_BUMP_G
#define IMU_BUMP_G 1.6f
#endif

#ifndef IMU_TREMOR_THRESH
#define IMU_TREMOR_THRESH 0.15f  // rough HP magnitude threshold (g)
#endif

// Voiced heuristic thresholds
#ifndef VOICED_MIN_SND
#define VOICED_MIN_SND 2000.0f   // scaled abs-average proxy before u16 mapping
#endif

#ifndef VOICED_MAX_ZCR
#define VOICED_MAX_ZCR 0.12f     // fraction of ZCR (low ZCR indicates voiced)
#endif

// Extended audio feature parameters
#ifndef ROLLOFF_PERCENT
#define ROLLOFF_PERCENT 0.85f   // spectral rolloff cumulative energy percent
#endif

// Step detection (simple peak over threshold on IMU highpass magnitude)
#ifndef STEP_HP_THRESH_G
#define STEP_HP_THRESH_G 0.20f
#endif
#ifndef STEP_REFRACTORY_MS
#define STEP_REFRACTORY_MS 280
#endif

// MFCC settings
#ifndef MFCC_COEFFS
#define MFCC_COEFFS 13
#endif
#ifndef MFCC_BINS
#define MFCC_BINS 20
#endif
#ifndef MFCC_SCALE
#define MFCC_SCALE 256.0f   // int16 = coeff * MFCC_SCALE
#endif

// Clap detection
#ifndef CLAP_ABS_MIN
#define CLAP_ABS_MIN 120.0f   // abs-average proxy threshold
#endif
#ifndef CLAP_ZCR_MIN
#define CLAP_ZCR_MIN 0.35f
#endif
#ifndef CLAP_HOLD_MS
#define CLAP_HOLD_MS 400
#endif

// Sea level pressure for altitude (hPa)
#ifndef SEA_LEVEL_HPA
#define SEA_LEVEL_HPA 1013.25f
#endif
