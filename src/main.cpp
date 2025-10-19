// ambient-sensorsfusion/src/main.cpp
#include <Arduino.h>
#include <PDM.h>
#include <Arduino_APDS9960.h>
#include <Arduino_HTS221.h>
#include <Arduino_LPS22HB.h>
#include <Arduino_LSM9DS1.h>
#include <Wire.h>
#include <cstring>
#include <cctype>

#include "config.h"
#include "packet.h"
#include "dsp.h"
#include "tinyml.h"
#include "watermark.h"

static constexpr uint8_t CTRL_MAGIC0 = 0xA5;
static constexpr uint8_t CTRL_MAGIC1 = 0x5A;
static constexpr uint8_t CTRL_RESPONSE_SCENE = 0xFE;
static constexpr uint8_t CTRL_STATUS_SCENE   = 0xFD;
static constexpr size_t CTRL_MAX_PAYLOAD     = 32u;

enum ControlCommand : uint8_t {
  CTRL_SET_MODE = 0x01,
  CTRL_SET_RATE = 0x02,
  CTRL_SET_DEBUG = 0x03,
  CTRL_SET_SEA = 0x04,
  CTRL_REQ_STAT = 0x05,
};

struct ControlState {
  bool waiting_payload;
  uint8_t cmd;
  uint8_t len;
  uint8_t idx;
  uint8_t payload[CTRL_MAX_PAYLOAD];
};

static ControlState g_ctrl_state = {false, 0, 0, 0, {0}};

static uint32_t feature_rate_hz = FEATURE_HZ;     // runtime-adjustable
static uint32_t feature_period_ms = 1000 / FEATURE_HZ;
static bool json_debug = (ENABLE_JSON_DEBUG != 0);
static char g_mode[12] = "WEATHER";
static bool g_has_hts = false;
static float g_sea_level_hpa = SEA_LEVEL_HPA;

// CLI line buffer
static char cli_buf[64];
static size_t cli_len = 0;

// Sensor init flags
static bool s_apds_ok = false;
static bool s_hts_ok  = false;
static bool s_baro_ok = false;
static bool s_imu_ok  = false;
static bool s_pdm_ok  = false;

// Heartbeat
static bool hb_state = false;
static uint32_t bump_flash_until = 0;

// Helper: robust millis diff
static inline uint32_t since(uint32_t t) { return millis() - t; }

// Helper: soft reset if available
static void softReset() {
#if defined(NRF52_SERIES) || defined(ARDUINO_ARCH_NRF528x) || defined(ARDUINO_ARDUINO_NANO33BLE)
  NVIC_SystemReset();
#else
  // Fallback: do nothing
#endif
}

static void print_banner() {
  Serial.print("{\"app\":\""); Serial.print(APP_NAME);
  Serial.print("\",\"ver\":\""); Serial.print(APP_VERSION);
  Serial.print("\",\"rate\":"); Serial.print((int)feature_rate_hz);
  Serial.println("}");
}

static bool compute_dew_point(float tempC, float rh, float& dewC);
static void process_control_serial();
static void handle_control_command(uint8_t cmd, const uint8_t* payload, uint8_t len);
static void send_control_ack(uint8_t cmd, uint8_t status);
static void fill_feature_packet(EdgePacketV2& pkt, uint32_t now);
static bool apply_mode_string(const char* mode_upper);

template <typename Fn>
static bool init_sensor(const char* name, Fn&& fn, uint8_t attempts = 3, bool warn_on_fail = true) {
  bool ok = false;
  for (uint8_t i = 0; i < attempts && !ok; ++i) {
    ok = fn();
    if (!ok) delay(50);
  }
  if (!ok && warn_on_fail) {
    Serial.print("{\"warn\":\""); Serial.print(name); Serial.println(" init fail\"}");
  }
  return ok;
}

static bool compute_dew_point(float tempC, float rh, float& dewC);

static void cli_handle_line(const char* line) {
  if (strncmp(line, "DBG ", 4) == 0 || strncmp(line, "dbg ", 4) == 0) {
    int v = atoi(line + 4);
    json_debug = (v != 0);
    Serial.print("{\"ok\":\"DBG\",\"v\":"); Serial.print(json_debug ? 1 : 0); Serial.println("}");
  } else if (strncmp(line, "RATE ", 5) == 0) {
    int v = atoi(line + 5);
    if (v < 1) {
      v = 1;
    } else if (v > 5) {
      v = 5;
    }
    feature_rate_hz = (uint32_t)v;
    feature_period_ms = (uint32_t)(1000UL / feature_rate_hz);
    Serial.print("{\"ok\":\"RATE\",\"v\":"); Serial.print((int)feature_rate_hz); Serial.println("}");
  } else if (strncmp(line, "RST", 3) == 0) {
    Serial.println("{\"ok\":\"RST\"}");
    delay(20);
    softReset();
  } else if (strncmp(line, "SCAN", 4) == 0 || strncmp(line, "I2C", 3) == 0) {
    // I2C scan utility (prints detected addresses)
    Wire.begin();
    Serial.print("{\"i2c\":[");
    bool first = true;
    for (uint8_t addr = 1; addr < 127; ++addr) {
      Wire.beginTransmission(addr);
      uint8_t err = Wire.endTransmission();
      if (err == 0) {
        if (!first) Serial.print(',');
        Serial.print("\"0x");
        if (addr < 16) Serial.print('0');
        Serial.print(addr, HEX);
        Serial.print("\"");
        first = false;
      }
    }
    Serial.println("]}");
  } else if (strncmp(line, "MODE ", 5) == 0) {
    const char* m = line + 5;
    // sanitize and upper-case
    char buf[12]; size_t i=0; for (; i < sizeof(buf)-1 && m[i] && m[i] != '\r' && m[i] != '\n'; ++i) { char c=m[i]; if (c>='a'&&c<='z') c = c - 'a' + 'A'; buf[i]=c; } buf[i]='\0';
    dsp_set_mode(buf);
    strncpy(g_mode, buf, sizeof(g_mode)); g_mode[sizeof(g_mode)-1]='\0';
    Serial.print("{\"ok\":\"MODE\",\"v\":\""); Serial.print(g_mode); Serial.println("\"}");
  } else if (strncmp(line, "P0 ", 3) == 0) {
    float v = atof(line + 3);
    if (v > 500.0f && v < 1100.0f) {
      g_sea_level_hpa = v;
      dsp_set_sea_level(v);
      Serial.print("{\"ok\":\"P0\",\"v\":"); Serial.print(v, 1); Serial.println("}");
    } else {
      Serial.println("{\"err\":\"bad_p0\"}");
    }
  } else if (strncmp(line, "RETRY", 5) == 0 || strncmp(line, "INIT", 4) == 0) {
    // Re-initialize sensors without a reset
    bool ap = APDS.begin();
    bool ht = HTS.begin();
    bool bp = BARO.begin();
    bool im = IMU.begin();
    s_apds_ok = ap; s_hts_ok = ht; s_baro_ok = bp; s_imu_ok = im;
    Serial.print("{\"ok\":\"RETRY\",\"apds\":"); Serial.print(ap ? 1 : 0);
    Serial.print(",\"hts\":"); Serial.print(ht ? 1 : 0);
    Serial.print(",\"baro\":"); Serial.print(bp ? 1 : 0);
    Serial.print(",\"imu\":"); Serial.print(im ? 1 : 0);
    Serial.println("}");
  } else if (strncmp(line, "I2CRES", 6) == 0 || strncmp(line, "BUSFIX", 6) == 0) {
    // Soft re-init I2C and rescan (portable across cores)
    Wire.begin();
    Wire.setClock(400000);
    Serial.print("{\"ok\":\"I2CRES\",\"i2c\":[");
    bool first = true;
    for (uint8_t addr = 1; addr < 127; ++addr) {
      Wire.beginTransmission(addr);
      uint8_t err = Wire.endTransmission();
      if (err == 0) {
        if (!first) Serial.print(',');
        Serial.print("\"0x");
        if (addr < 16) Serial.print('0');
        Serial.print(addr, HEX);
        Serial.print("\"");
        first = false;
      }
    }
    Serial.println("]}");
  } else if (strncmp(line, "HELP", 4) == 0) {
    Serial.println("{\"ok\":\"HELP\",\"cmd\":[\"DBG 1|0\",\"RATE 1..5\",\"RST\",\"SCAN\",\"I2C\",\"RETRY\",\"INIT\",\"I2CRES\",\"BUSFIX\",\"MODE X\",\"P0 hPa\",\"STAT\"]}");
  } else if (strncmp(line, "STAT", 4) == 0) {
    Serial.print("{\"ok\":\"STAT\",");
    Serial.print("\"apds\":"); Serial.print(s_apds_ok ? 1 : 0); Serial.print(',');
    Serial.print("\"hts\":");  Serial.print(s_hts_ok ? 1 : 0);  Serial.print(',');
    Serial.print("\"baro\":"); Serial.print(s_baro_ok ? 1 : 0); Serial.print(',');
    Serial.print("\"imu\":");  Serial.print(s_imu_ok ? 1 : 0);  Serial.print(',');
    Serial.print("\"lux\":");  Serial.print(getLux(), 2);      Serial.print(',');
    Serial.print("\"p\":");     Serial.print(getPress(), 1);    Serial.print(',');
    Serial.print("\"imu_rms\":"); Serial.print(getImuRms(), 3); Serial.print(',');
    Serial.print("\"mode\":\""); Serial.print(g_mode); Serial.print("\",");
    Serial.print("\"steps\":"); Serial.print(getStepCount()); Serial.print(',');
    float dew_stat = 0.0f; bool dew_ok = (s_hts_ok && compute_dew_point(getTempC(), getRH(), dew_stat));
    Serial.print("\"dew\":"); if (dew_ok) Serial.print(dew_stat, 2); else Serial.print("null"); Serial.print(',');
    Serial.print("\"sea\":"); Serial.print(g_sea_level_hpa, 1); Serial.print(',');
    Serial.print("\"alt\":"); Serial.print(getAltitudeDm() / 10.0f, 1); Serial.print(',');
    Serial.print("\"act\":"); Serial.print((int)getActivityId());
    Serial.println("}");
  } else {
    Serial.print("{\"err\":\"bad_cmd\",\"cmd\":\""); Serial.print(line); Serial.println("\"}");
  }
}

static void cli_poll() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cli_buf[cli_len] = '\0';
      if (cli_len > 0) cli_handle_line(cli_buf);
      cli_len = 0;
    } else if (cli_len + 1 < sizeof(cli_buf)) {
      cli_buf[cli_len++] = (char)c;
    } else {
      // overflow: reset
      cli_len = 0;
    }
  }
}

// Read sensors and feed DSP scaler update
static float clear_to_lux(uint16_t clearCounts) {
  // approximate mapping of clear channel counts (0..65535) to lux range (0..2000)
  constexpr float SCALE = 2000.0f / 65535.0f;
  return (float)clearCounts * SCALE;
}

static void read_and_update_scalars() {
  float lux = getLux();
  uint8_t r = 0, g = 0, b = 0;

  if (s_apds_ok && APDS.colorAvailable()) {
    int ri = 0, gi = 0, bi = 0, ci = 0;
    if (APDS.readColor(ri, gi, bi, ci)) {
      r = (uint8_t)constrain(ri, 0, 255);
      g = (uint8_t)constrain(gi, 0, 255);
      b = (uint8_t)constrain(bi, 0, 255);
      lux = clear_to_lux((uint16_t)constrain(ci, 0, 65535));
    }
  }

  float tC = getTempC();
  float rh = getRH();
  if (s_hts_ok) {
    tC = HTS.readTemperature();
    rh = HTS.readHumidity();
  } else if (s_baro_ok) {
    // Sense Lite fallback: temperature from LPS22HB
    tC = BARO.readTemperature();
  }

  float p_hpa = getPress();
  if (s_baro_ok) {
    float p_kpa = BARO.readPressure(KILOPASCAL);
    p_hpa = p_kpa * 10.0f;
  }

  dsp_update_scalars(lux, r, g, b, tC, rh, p_hpa);
}

static void maybe_restart_pdm(uint32_t now) {
  // Guard: if ISR hasn't run in >500ms, restart PDM
  if (since(dsp_last_isr_ms()) > 500) {
    PDM.end();
    delay(5);
    s_pdm_ok = PDM.begin(PDM_CHANNELS, PDM_SAMPLE_RATE);
    PDM.onReceive(dsp_onPDM);
  }
}

static void fill_feature_packet(EdgePacketV2& pkt, uint32_t now) {
  std::memset(&pkt, 0, sizeof(pkt));
  pkt.ms = now;

  float lux = getLux();
  lux = constrain(lux, LUX_MIN, LUX_MAX);
  pkt.lux50 = scale_u16(lux, 50.0f);

  uint8_t r, g, b;
  getRGB(r, g, b);
  pkt.r = r;
  pkt.g = g;
  pkt.b = b;

  float temp_val = getTempC();
  float rh_val = getRH();
  bool temp_valid = (s_hts_ok || s_baro_ok);
  bool rh_valid = s_hts_ok;
  float dewC = 0.0f;
  bool dew_valid = false;
  if (temp_valid) temp_val = constrain(temp_val, TEMP_MIN_C, TEMP_MAX_C);
  if (rh_valid) {
    rh_val = constrain(rh_val, RH_MIN, RH_MAX);
    dew_valid = compute_dew_point(temp_val, rh_val, dewC);
  }

  if (temp_valid) {
    int32_t t_centi = (int32_t)lroundf(temp_val * 100.0f);
    if (t_centi < -32768) t_centi = -32768;
    else if (t_centi > 32767) t_centi = 32767;
    pkt.t_centi = (int16_t)t_centi;
    if (rh_valid) {
      int32_t rh_centi = (int32_t)lroundf(rh_val * 100.0f);
      if (rh_centi < 0) rh_centi = 0;
      else if (rh_centi > 65535) rh_centi = 65535;
      pkt.rh_centi = (uint16_t)rh_centi;
    } else {
      pkt.rh_centi = 0xFFFFu;
    }
  } else {
    pkt.t_centi = INT16_MIN;
    pkt.rh_centi = 0xFFFFu;
  }

  float p = constrain(getPress(), PRESS_MIN, PRESS_MAX);
  int32_t p_dec = (int32_t)lroundf(p * 10.0f);
  if (p_dec < 0) p_dec = 0;
  else if (p_dec > 65535) p_dec = 65535;
  pkt.p_dec = (uint16_t)p_dec;

  pkt.imu_rms1k = scale_u16(getImuRms(), 1000.0f);
  pkt.snd_rms = scale_u16(getSndRms(), SND_RMS_SCALE);

  float zcr = getZcr();
  if (zcr < 0.0f) zcr = 0.0f;
  else if (zcr > ZCR_MAX_NORM) zcr = ZCR_MAX_NORM;
  pkt.zcr = (uint16_t)lroundf((zcr / ZCR_MAX_NORM) * 65535.0f);

  for (int i = 0; i < 8; ++i) pkt.band[i] = getBand(i);

  pkt.spec_cent_hz  = getSpecCentroidHz();
  pkt.spec_flat_u16 = getSpecFlatnessU16();
  pkt.rolloff_hz    = getSpecRolloffHz();
  pkt.step_count    = getStepCount();
  pkt.cct_k         = getCCTK();
  if (dew_valid) {
    int32_t d = (int32_t)lroundf(dewC * 100.0f);
    if (d < -32768) d = -32768;
    else if (d > 32767) d = 32767;
    pkt.dew_centi = (int16_t)d;
  } else {
    pkt.dew_centi = INT16_MIN;
  }
  pkt.pitch_centi   = getPitchCenti();
  pkt.roll_centi    = getRollCenti();
  pkt.alt_dm        = getAltitudeDm();
  pkt.activity_id   = getActivityId();
  for (int i = 0; i < MFCC_COEFFS; ++i) pkt.mfcc[i] = getMfcc(i);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  watermark_touch();

  // Bring up I2C early; some boards prefer Wire active before sensor begin()
  Wire.begin();
  Wire.setClock(400000);

  Serial.begin(SERIAL_BAUD);
  while (!Serial) { delay(10); }

  // Print single-line banner
  print_banner();

  // Init sensors (graceful failure)
  s_apds_ok = init_sensor("APDS", [](){ return APDS.begin(); });
  s_baro_ok = init_sensor("LPS", [](){ return BARO.begin(); });
  s_imu_ok  = init_sensor("IMU", [](){ return IMU.begin(); });
  s_hts_ok  = init_sensor("HTS", [](){ return HTS.begin(); }, 3, false);
  g_has_hts = s_hts_ok;
  if (!g_has_hts && s_baro_ok) {
    Serial.println("{\"info\":\"HTS absent; using LPS temperature\"}");
  }
  if (!s_baro_ok) {
    Serial.println("{\"warn\":\"Pressure sensor unavailable; derived features limited\"}");
  }

  // DSP init and PDM mic
  dsp_init();
  PDM.onReceive(dsp_onPDM);
  s_pdm_ok = PDM.begin(PDM_CHANNELS, PDM_SAMPLE_RATE);
  if (!s_pdm_ok) {
    Serial.println("{\"warn\":\"PDM begin fail\"}");
  }

  dsp_set_mode(g_mode);
  dsp_set_sea_level(g_sea_level_hpa);

}

void loop() {
  static uint32_t t10 = millis();
  static uint32_t t2  = millis();
  static uint32_t t1  = millis();
  const uint32_t now = millis();

  // 10 Hz tick: DSP heavy lifting and scalar EMA updates
  if (since(t10) >= (1000 / DSP_HZ)) {
    t10 = now;
    read_and_update_scalars();
    dsp_tick_10hz();
  }

  // Feature packet stream at feature_rate_hz (default 2 Hz)
  if (since(t2) >= feature_period_ms) {
    t2 = now;
    {
      EdgePacketV2 pkt{};
      fill_feature_packet(pkt, now);
      pkt.scene_id = tinyml_scene_id();
      pkt.flags = getFlags();
      writePacketV2(pkt);
    }
    tinyml_tick_2hz();
  }

  // 1 Hz heartbeat LED and JSON (optional)
  if (since(t1) >= 1000) {
    t1 = now;
    hb_state = !hb_state;

    if (json_debug) {
      Serial.print("{");
      Serial.print("\"lux\":"); Serial.print(getLux(), 1); Serial.print(',');
      Serial.print("\"t\":"); if (s_hts_ok || s_baro_ok) { Serial.print(getTempC(), 2); } else { Serial.print("null"); }
      Serial.print(',');
      Serial.print("\"rh\":");
      if (s_hts_ok) { Serial.print(getRH(), 1); } else { Serial.print("null"); }
      Serial.print(',');
      Serial.print("\"p\":");   Serial.print(getPress(), 1);  Serial.print(',');
      Serial.print("\"imu\":"); Serial.print(getImuRms(), 3); Serial.print(',');
      Serial.print("\"snd\":"); Serial.print(getSndRms(), 1); Serial.print(',');
      Serial.print("\"zcr\":"); Serial.print(getZcr(), 3);    Serial.print(',');
      Serial.print("\"cent\":"); Serial.print(getSpecCentroidHz()); Serial.print(',');
      Serial.print("\"flat\":"); Serial.print(getSpecFlatnessU16()); Serial.print(',');
      Serial.print("\"roll\":"); Serial.print(getSpecRolloffHz()); Serial.print(',');
      Serial.print("\"steps\":"); Serial.print(getStepCount()); Serial.print(',');
      Serial.print("\"cct\":"); Serial.print(getCCTK()); Serial.print(',');
      float dew_dbg = 0.0f; bool dew_ok_dbg = (s_hts_ok && compute_dew_point(getTempC(), getRH(), dew_dbg));
      Serial.print("\"dew\":"); if (dew_ok_dbg) Serial.print(dew_dbg, 2); else Serial.print("null"); Serial.print(',');
      Serial.print("\"pitch\":"); Serial.print(getPitchCenti()/100.0f, 2); Serial.print(',');
      Serial.print("\"roll\":"); Serial.print(getRollCenti()/100.0f, 2); Serial.print(',');
      Serial.print("\"alt\":"); Serial.print(getAltitudeDm()/10.0f, 1); Serial.print(',');
      Serial.print("\"act\":"); Serial.print((int)getActivityId()); Serial.print(',');
      Serial.print("\"flags\":"); Serial.print((int)getFlags());
      Serial.println("}");
    }
  }

  // PDM watchdog-like guard
  maybe_restart_pdm(now);

  process_control_serial();
  // CLI processing (non-blocking)
  cli_poll();

  // Short flash on bump/tremor
  uint8_t flags = getFlags();
  if ((flags & 0x03) != 0) { // bump or tremor
    bump_flash_until = now + 80; // keep LED high for 80 ms
  }

bool led_on = hb_state;
  if ((int32_t)(bump_flash_until - now) > 0) {
    led_on = true;
  }
  digitalWrite(LED_BUILTIN, led_on ? HIGH : LOW);
}

static bool apply_mode_string(const char* mode_upper) {
  if (!mode_upper) return false;
  if (strcmp(mode_upper, "WEATHER") == 0 || strcmp(mode_upper, "WALK") == 0 ||
      strcmp(mode_upper, "DRIVE") == 0 || strcmp(mode_upper, "OUTDOOR") == 0) {
    dsp_set_mode(mode_upper);
    strncpy(g_mode, mode_upper, sizeof(g_mode));
    g_mode[sizeof(g_mode) - 1] = '\0';
    return true;
  }
  return false;
}

static void send_control_ack(uint8_t cmd, uint8_t status) {
  EdgePacketV2 pkt{};
  pkt.ms = millis();
  pkt.lux50 = cmd;
  pkt.imu_rms1k = status;
  pkt.snd_rms = status;
  pkt.scene_id = CTRL_RESPONSE_SCENE;
  pkt.flags = status;
  writePacketV2(pkt);
}

static void handle_control_command(uint8_t cmd, const uint8_t* payload, uint8_t len) {
  switch (cmd) {
    case CTRL_SET_MODE: {
      if (len == 0 || len >= sizeof(g_mode)) {
        send_control_ack(cmd, 0x02);
        return;
      }
      char mode_buf[sizeof(g_mode)];
      for (uint8_t i = 0; i < len && i < sizeof(mode_buf) - 1; ++i) {
        char c = (char)payload[i];
        if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';
        mode_buf[i] = c;
      }
      mode_buf[len] = '\0';
      if (!apply_mode_string(mode_buf)) {
        send_control_ack(cmd, 0x03);
        return;
      }
      send_control_ack(cmd, 0x00);
      return;
    }
    case CTRL_SET_RATE: {
      if (len != 1) {
        send_control_ack(cmd, 0x02);
        return;
      }
      uint8_t rate = payload[0];
      if (rate < 1 || rate > 5) {
        send_control_ack(cmd, 0x03);
        return;
      }
      feature_rate_hz = rate;
      feature_period_ms = (uint32_t)(1000UL / feature_rate_hz);
      send_control_ack(cmd, 0x00);
      return;
    }
    case CTRL_SET_DEBUG: {
      if (len != 1) {
        send_control_ack(cmd, 0x02);
        return;
      }
      json_debug = (payload[0] != 0);
      send_control_ack(cmd, 0x00);
      return;
    }
    case CTRL_SET_SEA: {
      if (len != sizeof(float)) {
        send_control_ack(cmd, 0x02);
        return;
      }
      float sea = 0.0f;
      std::memcpy(&sea, payload, sizeof(float));
      if (!(sea > 500.0f && sea < 1100.0f)) {
        send_control_ack(cmd, 0x03);
        return;
      }
      g_sea_level_hpa = sea;
      dsp_set_sea_level(sea);
      send_control_ack(cmd, 0x00);
      return;
    }
    case CTRL_REQ_STAT: {
      EdgePacketV2 pkt{};
      fill_feature_packet(pkt, millis());
      pkt.scene_id = CTRL_STATUS_SCENE;
      pkt.flags = getFlags();
      writePacketV2(pkt);
      return;
    }
    default:
      send_control_ack(cmd, 0x7F);
      return;
  }
}

static void process_control_serial() {
  while (Serial.available()) {
    if (!g_ctrl_state.waiting_payload) {
      int peeked = Serial.peek();
      if (peeked < 0 || (uint8_t)peeked != CTRL_MAGIC0) return;
      if (Serial.available() < 4) return;
      Serial.read(); // magic0
      uint8_t magic1 = (uint8_t)Serial.read();
      uint8_t cmd    = (uint8_t)Serial.read();
      uint8_t len    = (uint8_t)Serial.read();
      if (magic1 != CTRL_MAGIC1) {
        continue;
      }
      if (len > CTRL_MAX_PAYLOAD) {
        // discard payload + checksum when available
        size_t discard = len + 1;
        while (discard && Serial.available()) {
          Serial.read();
          --discard;
        }
        send_control_ack(cmd, 0x02);
        continue;
      }
      g_ctrl_state.waiting_payload = true;
      g_ctrl_state.cmd = cmd;
      g_ctrl_state.len = len;
      g_ctrl_state.idx = 0;
    } else {
      if (Serial.available() < (g_ctrl_state.len - g_ctrl_state.idx + 1)) return;
      while (g_ctrl_state.idx < g_ctrl_state.len) {
        g_ctrl_state.payload[g_ctrl_state.idx++] = (uint8_t)Serial.read();
      }
      uint8_t checksum = (uint8_t)Serial.read();
      g_ctrl_state.waiting_payload = false;
      uint16_t sum = g_ctrl_state.cmd + g_ctrl_state.len;
      for (uint8_t i = 0; i < g_ctrl_state.len; ++i) sum += g_ctrl_state.payload[i];
      sum &= 0xFF;
      if ((uint8_t)sum != checksum) {
        send_control_ack(g_ctrl_state.cmd, 0x01);
        continue;
      }
      handle_control_command(g_ctrl_state.cmd, g_ctrl_state.payload, g_ctrl_state.len);
    }
  }
}

static bool compute_dew_point(float tempC, float rh, float& dewC) {
  if (rh <= 0.0f || rh > 100.0f) return false;
  const float a = 17.62f;
  const float b = 243.12f;
  float gamma = (a * tempC / (b + tempC)) + logf(rh / 100.0f);
  float dew = (b * gamma) / (a - gamma);
  dewC = dew;
  return true;
}
