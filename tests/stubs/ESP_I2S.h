#pragma once
#include "Arduino.h"
#define I2S_MODE_STD 0
#define I2S_DATA_BIT_WIDTH_16BIT 16
#define I2S_SLOT_MODE_STEREO 2
extern std::vector<int16_t> g_pcm;
struct I2SClass { void setPins(int, int, int, int, int) {} bool begin(int, int, int, int) { return true; } size_t write(uint8_t* p, size_t n) { int16_t* q = (int16_t*)p; g_pcm.insert(g_pcm.end(), q, q + n / 2); return n; } };
typedef void* TaskHandle_t; struct BeepStop {};
extern int g_beeps; inline void xTaskNotifyGive(TaskHandle_t) { }
extern bool g_beepRun; inline uint32_t ulTaskNotifyTake(int, uint32_t) { if (!g_beepRun) throw BeepStop(); g_beepRun = false; return 1; }
