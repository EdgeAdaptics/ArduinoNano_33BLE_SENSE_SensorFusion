// ambient-sensorsfusion/include/packet.h
#pragma once

#include <Arduino.h>
#include "config.h"

#pragma pack(push,1)
struct EdgePacket {
  uint32_t ms;        // uptime ms
  uint16_t lux50;     // lux * 50 (clamped 0..65535)
  uint8_t  r, g, b;   // APDS color 0..255
  int16_t  t_centi;   // temperature °C * 100
  uint16_t rh_centi;  // humidity % * 100
  uint16_t p_dec;     // pressure hPa * 10
  uint16_t imu_rms1k; // |a| in g * 1000
  uint16_t snd_rms;   // audio RMS proxy (abs avg), scaled
  uint16_t zcr;       // zero-cross rate (scaled)
  uint16_t band[8];   // 8-band Goertzel powers (log-scaled to u16)
  uint8_t  scene_id;  // TinyML class id (255 if unknown)
  uint8_t  flags;     // bit0=bump, bit1=tremor, bit2=voiced, bit3=stormTrend
};
#pragma pack(pop)

inline uint16_t clamp_u16(float x) {
  if (x < 0.0f) return 0;
  if (x > 65535.0f) return 65535;
  return static_cast<uint16_t>(x + 0.5f);
}

// Generic scaler with saturation to u16
inline uint16_t scale_u16(float v, float s) {
  return clamp_u16(v * s);
}

// Log power mapping: log(1 + k*p) normalized to 0..65535
inline uint16_t scale_logpow(float pwr) {
  float x = pwr;
  if (x < 0.0f) x = 0.0f;
  float y = logf(1.0f + LOGPOW_K * x);  // 0..log(1+LOGPOW_K*p)
  // normalize using a soft reference so that moderate powers use good dynamic range
  // Reference: log(1 + LOGPOW_K * Pref), choose Pref so y ~ 0.7 at typical speech/music
  const float Pref = 1e7f; // heuristic
  const float yden = logf(1.0f + LOGPOW_K * Pref);
  if (yden <= 0.0f) return 0;
  return clamp_u16((y / yden) * 65535.0f);
}

// Non-blocking write. Drops packet if TX buffer lacks space.
inline void writePacket(const EdgePacket& pkt) {
  static uint32_t dropCount = 0;
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&pkt);
  const size_t n = sizeof(EdgePacket);
#if defined(ARDUINO_ARCH_MBED) || defined(ARDUINO_ARCH_NRF528x) || defined(ARDUINO_ARDUINO_NANO33BLE)
  int avail = Serial.availableForWrite();
  if (avail < static_cast<int>(n)) {
    dropCount++;
    return; // drop current packet to avoid blocking
  }
#endif
  Serial.write(p, n);
  // Do not flush to preserve non-blocking behavior
  (void)dropCount;
}

#if EXTENDED_FEATURES
// Extended packet with richer DSP features. Backward-compatible option.
#pragma pack(push,1)
struct EdgePacketV2 {
  uint32_t ms;
  uint16_t lux50;
  uint8_t  r, g, b;
  int16_t  t_centi;
  uint16_t rh_centi;
  uint16_t p_dec;
  uint16_t imu_rms1k;
  uint16_t snd_rms;
  uint16_t zcr;
  uint16_t band[8];
  uint8_t  scene_id;
  uint8_t  flags;
  uint16_t spec_cent_hz;   // spectral centroid in Hz (0..8000)
  uint16_t spec_flat_u16;  // spectral flatness 0..65535
  uint16_t rolloff_hz;     // spectral rolloff frequency (Hz)
  uint16_t step_count;     // modulo u16
  uint16_t cct_k;          // correlated color temperature in Kelvin
  int16_t  dew_centi;      // dew point °C * 100 (INT16_MIN if invalid)
  int16_t  pitch_centi;    // pitch (deg * 100)
  int16_t  roll_centi;     // roll (deg * 100)
  int16_t  alt_dm;         // altitude decimeters (m * 10), signed
  uint8_t  activity_id;    // 0=idle,1=walk,2=run,3=vehicle
  int16_t  mfcc[MFCC_COEFFS]; // 13 MFCCs scaled by MFCC_SCALE
};
#pragma pack(pop)

inline void writePacketV2(const EdgePacketV2& pkt) {
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&pkt);
  const size_t n = sizeof(EdgePacketV2);
#if defined(ARDUINO_ARCH_MBED) || defined(ARDUINO_ARCH_NRF528x) || defined(ARDUINO_ARDUINO_NANO33BLE)
  int avail = Serial.availableForWrite();
  if (avail < static_cast<int>(n)) {
    return; // drop current packet to avoid blocking
  }
#endif
  Serial.write(p, n);
}
#endif
