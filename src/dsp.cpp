// ambient-sensorsfusion/src/dsp.cpp
#include <Arduino.h>
#include <PDM.h>
#include <Arduino_LSM9DS1.h>
#include "config.h"
#include "dsp.h"
#include "packet.h"

// Utilities
template <typename T>
static inline T clampT(T v, T lo, T hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

static inline float ema(float prev, float x, float a) {
  return prev + a * (x - prev);
}

// Ring buffer for latest PDM samples (power-of-two size)
static constexpr size_t RB_SIZE = 2048; // > 1600 (100ms @16kHz)
static volatile int16_t g_rb[RB_SIZE];
static volatile uint32_t g_rb_head = 0; // monotonically increasing

// ISR accumulators
static volatile uint32_t g_absSum = 0;
static volatile uint32_t g_zcCount = 0;
static volatile uint32_t g_isrCount = 0;
static volatile uint32_t g_sampCount = 0;
static volatile int16_t  g_prevSample = 0;
static volatile uint32_t g_lastIsrMs = 0;

// Audio features (EMA smoothed)
static float s_snd_absavg = 0.0f; // before u16 scaling
static float s_zcr_frac    = 0.0f; // 0..1
static uint16_t s_bands[8] = {0};
static uint16_t s_spec_cent_hz = 0;
static uint16_t s_spec_flat_u16 = 0;
static uint16_t s_spec_roll_hz = 0;
static int16_t  s_mfcc[MFCC_COEFFS] = {0};

// IMU features
static float s_imu_rms_g = 0.0f; // EMA of |a| (g)
static float s_imu_hp_g  = 0.0f; // simple HP magnitude for tremor heuristic
static uint8_t s_flags   = 0;    // bit0=bump, bit1=tremor, bit2=voiced, bit3=stormTrend
static uint16_t s_step_count = 0;
static uint32_t s_last_step_ms = 0;
static int16_t  s_pitch_centi = 0;
static int16_t  s_roll_centi  = 0;
static uint8_t  s_activity_id = 0;
static uint32_t s_clap_until_ms = 0;

// Scalars (smoothed via EMA), updated by main
static float s_lux = 0.0f;
static uint8_t s_rgb[3] = {0,0,0};
static float s_tempC = 0.0f;
static float s_rh    = 0.0f;
static float s_press = 1013.25f;
static uint16_t s_cct_k = 0;
static int16_t  s_alt_dm = 0;
static float    s_sea_level_hpa = SEA_LEVEL_HPA;

// Pressure trend ring (decimated)
static constexpr uint32_t BUCKET_TICKS = PRESS_TREND_BUCKET_SEC * DSP_HZ; // 5s * 10Hz = 50
static constexpr size_t TREND_LEN = PRESS_TREND_WINDOW_SEC / PRESS_TREND_BUCKET_SEC; // 600/5=120
static float s_press_ring[TREND_LEN] = {0};
static size_t s_press_idx = 0;
static uint32_t s_bucket_tick = 0;
static bool s_press_ring_init = false;
static uint32_t s_press_bucket_count = 0;
static uint32_t s_press_warm_buckets = PRESS_TREND_WARM_BUCKETS;

// Runtime thresholds (mode-configurable)
static float s_bump_g = IMU_BUMP_G;
static float s_tremor_thresh = IMU_TREMOR_THRESH;
static float s_voiced_min_snd = VOICED_MIN_SND;
static float s_voiced_max_zcr = VOICED_MAX_ZCR;
static float s_step_hp_thresh = STEP_HP_THRESH_G;
static uint32_t s_step_refrac_ms = STEP_REFRACTORY_MS;

// Forward declarations
static size_t copyFromRB(int16_t* dst, size_t N);
static float goertzelPower(const int16_t* x, size_t N, float fs, float f0);

void dsp_init() {
  // IMU init is handled in main (begin); reading is here
  s_snd_absavg = 0.0f;
  s_zcr_frac = 0.0f;
  s_imu_rms_g = 0.0f;
  s_imu_hp_g = 0.0f;
  s_flags = 0;
  s_step_count = 0;
  s_last_step_ms = 0;
  s_pitch_centi = 0;
  s_roll_centi = 0;
  s_activity_id = 0;
  s_clap_until_ms = 0;
  s_press_ring_init = false;
  s_press_idx = 0;
  s_bucket_tick = 0;
  s_press_bucket_count = 0;
  g_absSum = g_zcCount = g_isrCount = g_sampCount = 0;
  g_prevSample = 0;
  g_rb_head = 0;
  g_lastIsrMs = millis();
}

// PDM onReceive ISR-safe handler
void dsp_onPDM() {
  int bytes = PDM.available();
  if (bytes <= 0) return;
  static int16_t buf[256];
  while (bytes > 0) {
    int samplesToRead = bytes / 2;
    if (samplesToRead > (int)(sizeof(buf)/sizeof(buf[0]))) {
      samplesToRead = sizeof(buf)/sizeof(buf[0]);
    }
    int nread = PDM.read(buf, samplesToRead * 2);
    if (nread <= 0) break;
    int nsamp = nread / 2;
    for (int i = 0; i < nsamp; ++i) {
      int16_t s = buf[i];
      g_absSum += (uint16_t)abs(s);
      // zero-cross detection (sign change)
      if (((s ^ g_prevSample) & 0x8000) != 0) {
        g_zcCount++;
      }
      g_prevSample = s;
      // push to ring buffer
      uint32_t head = g_rb_head;
      g_rb[head & (RB_SIZE - 1)] = s;
      g_rb_head = head + 1;
    }
    g_sampCount += nsamp;
    bytes -= nread;
  }
  g_isrCount++;
  g_lastIsrMs = millis();
}

// Copy the last N samples from ring buffer into dst. Returns copied count (may be < N if insufficient data).
static size_t copyFromRB(int16_t* dst, size_t N) {
  size_t copied = 0;
  noInterrupts();
  uint32_t head = g_rb_head;
  interrupts();
  uint32_t available = (head > N) ? N : head;
  uint32_t start = head - available;
  for (uint32_t i = 0; i < available; ++i) {
    dst[i] = g_rb[(start + i) & (RB_SIZE - 1)];
  }
  copied = available;
  return copied;
}

// Goertzel power computation for a single frequency bin (real input)
static float goertzelPower(const int16_t* x, size_t N, float fs, float f0) {
  if (N == 0 || f0 <= 0.0f) return 0.0f;
  // Avoid exact Nyquist instability
  float f = (f0 >= (fs * 0.5f)) ? (fs * 0.49f) : f0;
  float kf = (N * f) / fs;
  int k = (int)(kf + 0.5f);
  float omega = 2.0f * (float)M_PI * ((float)k / (float)N);
  float coeff = 2.0f * cosf(omega);
  float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f;
  for (size_t n = 0; n < N; ++n) {
    s0 = x[n] + coeff * s1 - s2;
    s2 = s1;
    s1 = s0;
  }
  float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
  if (power < 0.0f) power = 0.0f;
  return power;
}

static void update_audio_features() {
  // Snapshot and reset ISR accumulators
  uint32_t absSum = 0, zc = 0, nsamp = 0;
  noInterrupts();
  absSum = g_absSum; g_absSum = 0;
  zc = g_zcCount; g_zcCount = 0;
  nsamp = g_sampCount; g_sampCount = 0;
  interrupts();

  if (nsamp > 0) {
    float absavg = (float)absSum / (float)nsamp; // proxy for RMS
    float zcr_frac = (float)zc / (float)nsamp;   // 0..~0.5
    s_snd_absavg = ema(s_snd_absavg, absavg, ALPHA_SND);
    s_zcr_frac    = ema(s_zcr_frac,    zcr_frac, ALPHA_ZCR);
  }

  // Goertzel on a fixed window
  static int16_t wbuf[GOERTZEL_N];
  size_t got = copyFromRB(wbuf, GOERTZEL_N);
  if (got == GOERTZEL_N) {
    for (size_t i = 0; i < 8; ++i) {
      float pwr = goertzelPower(wbuf, GOERTZEL_N, (float)PDM_SAMPLE_RATE, GOERTZEL_BANDS[i]);
      uint16_t sp = scale_logpow(pwr);
      // smooth band powers
      s_bands[i] = clamp_u16(ema((float)s_bands[i], (float)sp, ALPHA_BAND));
    }
    // Extended spectral features derived from 8 bands
    float eps = 1e-6f;
    float pow_lin[8];
    float sumP = 0.0f;
    for (int i = 0; i < 8; ++i) { float p = (float)s_bands[i] + eps; pow_lin[i] = p; sumP += p; }
    if (sumP < eps) sumP = eps;
    float num = 0.0f; for (int i = 0; i < 8; ++i) num += GOERTZEL_BANDS[i] * pow_lin[i];
    float centroid = num / sumP; if (centroid < 0) centroid = 0; if (centroid > 8000) centroid = 8000;
    s_spec_cent_hz = (uint16_t)(centroid + 0.5f);
    float sumLog = 0.0f; for (int i = 0; i < 8; ++i) sumLog += logf(pow_lin[i]);
    float gmean = expf(sumLog / 8.0f); float amean = sumP / 8.0f; float flat = (amean > eps) ? (gmean / amean) : 0.0f;
    if (flat < 0) flat = 0;
    else if (flat > 1) flat = 1;
    s_spec_flat_u16 = (uint16_t)(flat * 65535.0f + 0.5f);
    float target = sumP * ROLLOFF_PERCENT; float acc = 0.0f; float roll = 0.0f;
    for (int i = 0; i < 8; ++i) { acc += pow_lin[i]; if (acc >= target) { roll = GOERTZEL_BANDS[i]; break; } }
    if (roll < 0) roll = 0;
    else if (roll > 8000) roll = 8000;
    s_spec_roll_hz = (uint16_t)(roll + 0.5f);
    // MFCCs using MFCC_BINS mel-spaced Goertzel bins and DCT-II to MFCC_COEFFS
    static float melCenters[MFCC_BINS] = {0};
    static bool melInit = false;
    if (!melInit) {
      float fmin = 50.0f, fmax = (float)PDM_SAMPLE_RATE * 0.5f;
      auto hz2mel = [](float f){ return 2595.0f * log10f(1.0f + f / 700.0f); };
      auto mel2hz = [](float m){ return 700.0f * (powf(10.0f, m / 2595.0f) - 1.0f); };
      float mmin = hz2mel(fmin), mmax = hz2mel(fmax);
      for (int i = 0; i < MFCC_BINS; ++i) {
        float m = mmin + (mmax - mmin) * ((i + 0.5f) / MFCC_BINS);
        float cf = mel2hz(m);
        if (cf >= fmax) cf = fmax - 1.0f;
        melCenters[i] = cf;
      }
      melInit = true;
    }
    float e[MFCC_BINS];
    for (int i = 0; i < MFCC_BINS; ++i) {
      e[i] = goertzelPower(wbuf, GOERTZEL_N, (float)PDM_SAMPLE_RATE, melCenters[i]) + eps;
    }
    for (int i = 0; i < MFCC_BINS; ++i) e[i] = logf(e[i]);
    for (int k = 0; k < MFCC_COEFFS; ++k) {
      float c = 0.0f;
      for (int n = 0; n < MFCC_BINS; ++n) c += e[n] * cosf((float)M_PI * (n + 0.5f) * k / MFCC_BINS);
      float s = c * (MFCC_SCALE / MFCC_BINS);
      if (s < -32768.0f) s = -32768.0f;
      else if (s > 32767.0f) s = 32767.0f;
      s_mfcc[k] = (int16_t)lroundf(s);
    }
  }
  // Clap detection: high absavg + sufficient ZCR holds a flag for CLAP_HOLD_MS
  uint32_t now_ms2 = millis();
  if (s_snd_absavg > CLAP_ABS_MIN && s_zcr_frac > CLAP_ZCR_MIN) {
    s_clap_until_ms = now_ms2 + CLAP_HOLD_MS;
  }
  if ((int32_t)(s_clap_until_ms - now_ms2) > 0) s_flags |= 0x10; else s_flags &= (uint8_t)~0x10;
}

static void update_imu_features() {
  float ax, ay, az;
  if (IMU.accelerationAvailable()) {
    if (IMU.readAcceleration(ax, ay, az)) {
      float mag = sqrtf(ax*ax + ay*ay + az*az); // g units
      float prev = s_imu_rms_g;
      s_imu_rms_g = ema(s_imu_rms_g, mag, ALPHA_IMU_RMS);
      float hp = mag - s_imu_rms_g; // simple HP
      s_imu_hp_g = ema(s_imu_hp_g, fabsf(hp), 0.3f);

      // Flags
      // bump
      if (mag > s_bump_g) {
        s_flags |= 0x01;
      } else {
        s_flags &= (uint8_t)~0x01;
      }
      // tremor (approximate)
      if (s_imu_hp_g > s_tremor_thresh) {
        s_flags |= 0x02;
      } else {
        s_flags &= (uint8_t)~0x02;
      }
      // step detection
      uint32_t now_ms = millis();
      if (s_imu_hp_g > s_step_hp_thresh) {
        if ((now_ms - s_last_step_ms) > s_step_refrac_ms) {
          s_step_count++;
          s_last_step_ms = now_ms;
        }
      }
      // Orientation (pitch/roll)
      float pitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * (180.0f / (float)M_PI);
      float roll  = atan2f(ay, az) * (180.0f / (float)M_PI);
      static float ep = 0.0f, er = 0.0f;
      ep = ema(ep, pitch, 0.2f);
      er = ema(er, roll, 0.2f);
      int32_t pc = (int32_t)lroundf(ep * 100.0f);
      if (pc < -32768) pc = -32768;
      else if (pc > 32767) pc = 32767;
      s_pitch_centi = (int16_t)pc;
      int32_t rc = (int32_t)lroundf(er * 100.0f);
      if (rc < -32768) rc = -32768;
      else if (rc > 32767) rc = 32767;
      s_roll_centi = (int16_t)rc;
      // Activity classification
      float step_rate = 0.0f;
      if ((now_ms - s_last_step_ms) < 3000) {
        float dt = (float)(now_ms - s_last_step_ms) / 1000.0f;
        if (dt > 0.0f) step_rate = 60.0f / dt;
      }
      uint8_t act = 0;
      if (step_rate >= 140.0f) act = 2;
      else if (step_rate >= 60.0f) act = 1;
      else if (s_imu_rms_g > 1.05f && s_imu_hp_g < 0.12f) act = 3;
      s_activity_id = act;
      (void)prev;
    }
  }
}

void dsp_tick_10hz() {
  update_audio_features();
  update_imu_features();

  // voiced heuristic from audio features
  bool voiced = (s_snd_absavg > s_voiced_min_snd) && (s_zcr_frac < s_voiced_max_zcr);
  if (voiced) s_flags |= 0x04; else s_flags &= (uint8_t)~0x04;

  // Update orientation and activity based on last IMU snapshot here as needed
  // (orientation computed in update_imu_features when data available)

  // pressure trend ring keeps updated in dsp_update_scalars via decimation
}

void dsp_update_scalars(float lux, uint8_t r, uint8_t g, uint8_t b,
                        float tempC, float rh, float press_hpa) {
  // clamp inputs
  lux = clampT(lux, LUX_MIN, LUX_MAX);
  tempC = clampT(tempC, TEMP_MIN_C, TEMP_MAX_C);
  rh = clampT(rh, RH_MIN, RH_MAX);
  press_hpa = clampT(press_hpa, PRESS_MIN, PRESS_MAX);

  s_lux   = ema(s_lux,   lux,   ALPHA_LUX);
  s_tempC = ema(s_tempC, tempC, ALPHA_TEMP);
  s_rh    = ema(s_rh,    rh,    ALPHA_RH);
  s_press = ema(s_press, press_hpa, ALPHA_PRESS);
  s_rgb[0] = r; s_rgb[1] = g; s_rgb[2] = b;
  // Approximate CCT from RGB
  float R = r / 255.0f, G = g / 255.0f, B = b / 255.0f;
  float X = 0.4124f*R + 0.3576f*G + 0.1805f*B;
  float Y = 0.2126f*R + 0.7152f*G + 0.0722f*B;
  float Z = 0.0193f*R + 0.1192f*G + 0.9505f*B;
  float denom = (X + Y + Z);
  if (denom > 1e-6f) {
    float x = X / denom; float y = Y / denom;
    float n = (x - 0.3320f) / (0.1858f - y);
    float cct = 449.0f*n*n*n + 3525.0f*n*n + 6823.3f*n + 5520.33f;
    if (cct < 0) cct = 0;
    else if (cct > 65535) cct = 65535;
    s_cct_k = (uint16_t)(cct + 0.5f);
  }
  // Altitude from pressure
  if (press_hpa > 0.0f) {
    float ratio = press_hpa / s_sea_level_hpa;
    float alt_m = 44330.0f * (1.0f - powf(ratio, 0.1903f));
    static float s_alt_ema = 0.0f;
    s_alt_ema = ema(s_alt_ema, alt_m, 0.2f);
    int32_t dm = (int32_t)lroundf(s_alt_ema * 10.0f);
    if (dm < -32768) dm = -32768;
    else if (dm > 32767) dm = 32767;
    s_alt_dm = (int16_t)dm;
  }

  // pressure trend decimation
  s_bucket_tick++;
  if (s_bucket_tick >= BUCKET_TICKS) {
    s_bucket_tick = 0;
    s_press_ring[s_press_idx] = s_press;
    if (!s_press_ring_init) {
      // Initialize full ring with current pressure first time
      for (size_t i = 0; i < TREND_LEN; ++i) s_press_ring[i] = s_press;
      s_press_ring_init = true;
    }
    if (s_press_bucket_count < 0xFFFFFFFFu) s_press_bucket_count++;
    size_t oldIdx = (s_press_idx + 1) % TREND_LEN;
    float oldP = s_press_ring[oldIdx];
    float drop = oldP - s_press; // positive if dropping
    // Only evaluate storm trend after warm-up
    if (s_press_bucket_count >= s_press_warm_buckets) {
      if (drop > PRESS_DROP_HPA_THRESHOLD) {
        s_flags |= 0x08; // stormTrend
      } else {
        s_flags &= (uint8_t)~0x08;
      }
    } else {
      s_flags &= (uint8_t)~0x08;
    }
    s_press_idx = (s_press_idx + 1) % TREND_LEN;
  }
}

// Accessors
float getLux() { return s_lux; }
void  getRGB(uint8_t& r, uint8_t& g, uint8_t& b) { r = s_rgb[0]; g = s_rgb[1]; b = s_rgb[2]; }
float getTempC() { return s_tempC; }
float getRH() { return s_rh; }
float getPress() { return s_press; }
float getImuRms() { return s_imu_rms_g; }
float getSndRms() { return s_snd_absavg; }
float getZcr() { return s_zcr_frac; }
uint16_t getBand(size_t i) { return (i < 8) ? s_bands[i] : 0; }
uint8_t getFlags() { return s_flags; }
uint32_t dsp_last_isr_ms() { return g_lastIsrMs; }
uint16_t getSpecCentroidHz() { return s_spec_cent_hz; }
uint16_t getSpecFlatnessU16() { return s_spec_flat_u16; }
uint16_t getSpecRolloffHz() { return s_spec_roll_hz; }
uint16_t getStepCount() { return s_step_count; }
uint16_t getCCTK() { return s_cct_k; }
int16_t  getPitchCenti() { return s_pitch_centi; }
int16_t  getRollCenti() { return s_roll_centi; }
int16_t  getAltitudeDm() { return s_alt_dm; }
uint8_t  getActivityId() { return s_activity_id; }
int16_t  getMfcc(size_t i) { return (i < MFCC_COEFFS) ? s_mfcc[i] : 0; }

void dsp_set_sea_level(float hpa) {
  if (hpa > 500.0f && hpa < 1100.0f) {
    s_sea_level_hpa = hpa;
  }
}

// Mode profiles
void dsp_set_mode(const char* name) {
  // Defaults
  s_bump_g = IMU_BUMP_G;
  s_tremor_thresh = IMU_TREMOR_THRESH;
  s_voiced_min_snd = VOICED_MIN_SND;
  s_voiced_max_zcr = VOICED_MAX_ZCR;
  s_step_hp_thresh = STEP_HP_THRESH_G;
  s_step_refrac_ms = STEP_REFRACTORY_MS;
  s_press_warm_buckets = PRESS_TREND_WARM_BUCKETS;

  if (!name) return;
  if (strcmp(name, "WEATHER") == 0) {
    s_bump_g = 2.0f;
    s_tremor_thresh = 0.25f;
    s_voiced_min_snd = VOICED_MIN_SND * 2.0f;
    s_voiced_max_zcr = VOICED_MAX_ZCR * 0.9f;
    s_step_hp_thresh = 0.4f;
    s_step_refrac_ms = 500;
    s_press_warm_buckets = 24; // ~120s
  } else if (strcmp(name, "WALK") == 0) {
    s_bump_g = 1.2f;
    s_tremor_thresh = 0.12f;
    s_voiced_min_snd = VOICED_MIN_SND * 0.8f;
    s_voiced_max_zcr = VOICED_MAX_ZCR * 1.2f;
    s_step_hp_thresh = 0.18f;
    s_step_refrac_ms = 280;
    s_press_warm_buckets = PRESS_TREND_WARM_BUCKETS;
  } else if (strcmp(name, "DRIVE") == 0) {
    s_bump_g = 2.5f;
    s_tremor_thresh = 0.2f;
    s_voiced_min_snd = VOICED_MIN_SND;
    s_voiced_max_zcr = VOICED_MAX_ZCR;
    s_step_hp_thresh = 100.0f; // effectively off
    s_step_refrac_ms = 1000;
    s_press_warm_buckets = 24;
  } else if (strcmp(name, "OUTDOOR") == 0) {
    s_bump_g = 1.6f;
    s_tremor_thresh = 0.18f;
    s_voiced_min_snd = VOICED_MIN_SND * 1.2f;
    s_voiced_max_zcr = VOICED_MAX_ZCR * 1.6f;
    s_step_hp_thresh = 0.22f;
    s_step_refrac_ms = 300;
    s_press_warm_buckets = 24;
  }
}
