# ambient-sensorsfusion (Arduino Nano 33 BLE Sense)

Production-ready PlatformIO firmware that fuses onboard sensors, computes TinyML-ready features, and streams compact binary packets over USB serial at 2 Hz (with optional JSON debug). Modular design keeps DSP and protocol self-contained for easy reuse.

- Board: Arduino Nano 33 BLE Sense (nRF52840)
- Sensors: APDS9960 (color/lux), HTS221 (temp/RH), LPS22HB (pressure), LSM9DS1 (IMU), PDM mic
- Transport: USB CDC Serial (primary).
- Cadence: 2 Hz feature output; internal DSP at 10 Hz; PDM mic at 16 kHz mono (ISR-safe).

## Layout

```
ambient-sensorsfusion/
  platformio.ini
  README.md
  src/
    main.cpp
    dsp.cpp
    tinyml.cpp
  include/
    config.h
    packet.h
    dsp.h
    tinyml.h
```

## Packet Spec (single superset)

Binary, packed little-endian, 84 bytes.

```
#pragma pack(push,1)
struct EdgePacketV2 {
  uint32_t ms;        // uptime ms
  uint16_t lux50;     // lux * 50 (clamped 0..65535)
  uint8_t  r,g,b;     // APDS color 0..255
  int16_t  t_centi;   // temperature °C * 100 (INT16_MIN if invalid)
  uint16_t rh_centi;  // humidity % * 100 (0xFFFF if invalid/unavailable)
  uint16_t p_dec;     // pressure hPa * 10
  uint16_t imu_rms1k; // |a| in g * 1000
  uint16_t snd_rms;   // audio RMS proxy (abs avg), scaled
  uint16_t zcr;       // zero-cross rate (scaled)
  uint16_t band[8];   // 8-band Goertzel powers (log-scaled to u16)
  uint8_t  scene_id;  // TinyML class id (255 if unknown)
  uint8_t  flags;     // bit0=bump, bit1=tremor, bit2=voiced, bit3=stormTrend
  uint16_t spec_cent_hz;   // spectral centroid (Hz)
  uint16_t spec_flat_u16;  // spectral flatness (0..65535)
  uint16_t rolloff_hz;     // spectral rolloff (Hz)
  uint16_t step_count;     // steps (mod 65535)
  uint16_t cct_k;          // correlated color temperature (K)
  int16_t  pitch_centi;    // pitch (deg * 100)
  int16_t  roll_centi;     // roll (deg * 100)
  int16_t  alt_dm;         // altitude decimeters (m * 10), signed
  uint8_t  activity_id;    // 0=idle,1=walk,2=run,3=vehicle
  int16_t  mfcc[13];       // 13 MFCCs (scaled by MFCC_SCALE)
};
#pragma pack(pop)
```

Helpers (see `include/packet.h`):
- `uint16_t scale_u16(float v, float s)`
- `uint16_t scale_logpow(float pwr)`
- `void writePacket(const EdgePacket& pkt)`

## Build and Run

- Install PlatformIO (VS Code extension or CLI)
- Connect the Nano 33 BLE Sense via USB
- Build & upload:

```
pio run -t upload
```

- Open serial monitor at 115200 baud:

```
pio device monitor -b 115200
```

## Testing

- Run on-device Unity tests (packet helpers & scaling):

```
pio test -e nano33ble
```

- Host-side packet validation (requires Python 3 + `pip install pyserial`):

```
python tools/packet_decode.py --port COM5 --count 10
```

- End-to-end firmware check (requires `pip install pyserial`):

```
python tools/validate_firmware.py --port COM5 --count 50 --mode WALK
```

ZeroMQ bridge (publish JSON over IPC/TCP):

```
pip install pyzmq pyserial
python tools/bridge_zmq.py --port COM5 --bind tcp://127.0.0.1:5555
```

## Watermark & Signing

- The firmware embeds a 256-bit watermark in section `.edge_watermark`. You can
  confirm it with `arm-none-eabi-nm firmware.elf | grep edge_watermark`.
- Sign binaries with Ed25519 (requires `pip install pynacl`):

```
python tools/sign_firmware.py --bin .pio/build/nano33ble/firmware.bin --key secrets/ed25519_sk.hex
```

- Verify signatures before flashing:

```
python tools/verify_signature.py --bin firmware.bin --manifest firmware.bin.sig.json
```

## Features and Timing

- 10 Hz loop (every 100 ms):
  - DSP: PDM audio accumulators -> abs-average (RMS proxy), ZCR
  - Goertzel bands (8): 125, 250, 500, 1000, 2000, 3000, 5000, 8000 Hz (log-scaled)
  - IMU: |a| magnitude EMA; bump (>1.6 g) and tremor (approx via highpass magnitude)
  - Scalars (main): lux, RGB, temp, RH, pressure smoothed via EMA and clamped
- 2 Hz loop (every 500 ms default):
  - Build `EdgePacket` and stream binary over USB CDC Serial
  - `scene_id = tinyml_scene_id()` (stub returns 255 by default)
- Watchdog-like guard: restart PDM if no ISR activity for >500 ms
- LED heartbeat at 1 Hz; short flash on bump/tremor
- Extended features: spectral centroid/flatness/rolloff, MFCCs (13), CCT, dew point, pitch/roll, altitude, step count, activity id, clap flag (flags bit4)

## CLI

Commands are newline-terminated (serial monitor or host bridge):

- `DBG 1|0` - enable/disable JSON debug stream
- `RATE 1..5` - change packet output rate (Hz)
- `RST` - soft reset (if supported)
- `SCAN` / `I2C` - scan the I2C bus
- `RETRY` / `INIT` - re-run sensor initialization (no reset)
- `I2CRES` / `BUSFIX` - attempt to free a stuck I2C bus
- `MODE WEATHER|WALK|DRIVE|OUTDOOR` - swap sensor fusion profile
- `P0 hPa` - set sea-level reference pressure for altitude
- `STAT` - single status JSON with sensor health & derived values
- `HELP` - list commands

Unknown commands emit a one-shot error JSON.

### Modes

- **WEATHER** - emphasizes pressure trend stability, higher motion thresholds
- **WALK** - responsive steps, speech detection, balanced smoothing
- **DRIVE** - raises bump thresholds, suppresses step detection, vehicle context
- **OUTDOOR** - longer smoothing for lux/pressure, tolerant audio thresholds

Default mode on boot is **WEATHER**, tuned for hanging the board on a window or balcony to monitor outdoor conditions. Switch at runtime with `MODE ...` if you need walk/drive/outdoor profiles.

## Binary Control Frames

Binary control frames let host software configure the firmware without sending ASCII commands. Frame layout:

- Byte 0: 0xA5
- Byte 1: 0x5A
- Byte 2: command id
- Byte 3: payload length (0..32)
- Bytes 4..(3+len): payload data
- Final byte: checksum = (cmd + len + sum(payload bytes)) & 0xFF

Supported commands:
- 0x01 (`SET_MODE`): ASCII payload (no terminator) `WEATHER`, `WALK`, `DRIVE`, or `OUTDOOR`
- 0x02 (`SET_RATE`): single byte (1..5 Hz)
- 0x03 (`SET_DEBUG`): single byte (0 = off, 1 = JSON debug on)
- 0x04 (`SET_SEA`): little-endian float sea-level pressure (hPa)
- 0x05 (`REQ_STAT`): no payload; device emits a snapshot packet

Responses reuse the 84-byte `EdgePacketV2` envelope:
- `scene_id = 0xFE` carries an acknowledgement (`lux50 = command id`, `flags = status`, 0 = OK)
- `scene_id = 0xFD` carries a status snapshot (`REQ_STAT` command)

Host software should watch `scene_id` to distinguish sensor data from control acks.

## JSON Debug Mode

- Enable at compile-time with `-DENABLE_JSON_DEBUG=1` (already declared in `platformio.ini`), or at runtime with `DBG 1`.
- Prints a compact line per second: `lux, t, rh, dew, p, imu, snd, zcr, cent, flat, roll, steps, cct, pitch, roll, alt, act, flags`.

## CPU/RAM Footprint

- Audio ring buffer: 2048 int16 (~4 KB)
- Goertzel window: 512 int16 (~1 KB, stack/static)
- MFCC scratch (Goertzel + DCT): ~600 bytes (stack)
- Pressure trend ring: 120 floats (~480 B)
- No dynamic allocations in hot paths; ISR does minimal arithmetic and ring writes.

## Notes

- DSP and packet helpers are framework-agnostic and easy to port.
- BLE support is omitted, focusing validation on USB serial transport.
- The 8000 Hz Goertzel bin is clamped below Nyquist to avoid instability.

## Acceptance Tests

- Build succeeds with default flags.
- Serial banner appears on boot with version and rate, e.g.:
  - `{"app":"ambient-sensorsfusion","ver":"1.0.0","rate":2}`
- Binary packets at ~2 Hz; each exactly `sizeof(EdgePacketV2)` bytes.
- Light test: cover/uncover sensor - `lux50` changes smoothly (no jitter bursts).
- Sound test: clap or play music - `snd_rms`, `zcr`, spectral centroid/rolloff, and MFCCs respond; clap flag asserts.
- IMU test: tap board - `imu_rms1k` spikes; bump/tremor flags flash the LED; step counter increments when walking.
- Pressure/Temp metrics stay within reasonable ranges with smooth transitions; dew/altitude behave sensibly.
- With JSON debug ON, prints one compact line/sec and does not flood.

## License

Apache License 2.0







