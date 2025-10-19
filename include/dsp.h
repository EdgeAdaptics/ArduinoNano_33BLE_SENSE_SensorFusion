// ambient-sensorsfusion/include/dsp.h
#pragma once

#include <Arduino.h>

// DSP init and periodic processing
void dsp_init();
void dsp_onPDM();                 // ISR callback for PDM
void dsp_tick_10hz();             // called every 100 ms

// Optional: push latest scalar sensor readings (lux/rgb/temp/rh/press) for smoothing
void dsp_update_scalars(float lux, uint8_t r, uint8_t g, uint8_t b,
                        float tempC, float rh, float press_hpa);

// Accessors (smoothed values)
float getLux();
void  getRGB(uint8_t& r, uint8_t& g, uint8_t& b);
float getTempC();
float getRH();
float getPress();

// Audio/IMU features
float getImuRms();           // g units (EMA)
float getSndRms();           // abs-average proxy (EMA, scaled domain before u16)
float getZcr();              // fraction 0..1
uint16_t getBand(size_t i);  // log-scaled to u16 (0..65535)
uint8_t getFlags();          // bit flags (bump,tremor,voiced,stormTrend)
// Extended features
uint16_t getSpecCentroidHz();
uint16_t getSpecFlatnessU16();
uint16_t getSpecRolloffHz();
uint16_t getStepCount();
uint16_t getCCTK();
int16_t  getPitchCenti();
int16_t  getRollCenti();
int16_t  getAltitudeDm();
uint8_t  getActivityId();
int16_t  getMfcc(size_t i);

// Mode profile selection
// name: "WEATHER", "WALK", "DRIVE", "OUTDOOR"
void dsp_set_mode(const char* name);
void dsp_set_sea_level(float hpa);

// Utilities
uint32_t dsp_last_isr_ms();  // last time ISR ran (for stall detection)
