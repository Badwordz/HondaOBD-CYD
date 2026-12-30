#pragma once
// Schakelpiepje voor de Hosyond 2.8" ESP32-S3 (ES3C28P): ES8311-codec + versterker.
// Een eigen taak speelt het piepje, zodat tekenen en OBD er nooit op hoeven te wachten.
#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <ESP_I2S.h>

#define PIN_AMP_EN     1        // versterker, actief LAAG
#define PIN_I2S_MCLK   4
#define PIN_I2S_BCLK   5
#define PIN_I2S_LRC    7
#define PIN_I2S_DOUT   8        // data naar de codec
#define BEEP_RATE      24000
#define BEEP_MS        150
#define AMP_WARM_MS    220      // gemeten: de versterker geeft pas zo'n 200 ms na het inschakelen geluid
#define AMP_HOLD_MS    3000     // na de laatste beepArm() nog zo lang aan laten

static I2SClass beepI2s;
static TaskHandle_t beepTaskH = nullptr;
static volatile int beepHz = 1800, beepVol = 10;   // toon en volume (1-10) van het gevraagde piepje

// de codec zit op dezelfde I2C-bus als de touch: alleen aanroepen voordat de touch gelezen wordt
static volatile bool beepReq = false;
static volatile uint32_t beepArmT = 0;            // laatste beepArm(); 0 = nooit
static bool beepCodecInit(int port) {
  static const uint8_t seq[][2] = {
    {0x00, 0x1F}, {0x00, 0x00}, {0x00, 0x80},                    // reset, daarna aan (slave)
    {0x44, 0x08}, {0x44, 0x08}, {0x01, 0x30}, {0x02, 0x00}, {0x03, 0x10}, {0x16, 0x24},
    {0x04, 0x10}, {0x05, 0x00}, {0x0B, 0x00}, {0x0C, 0x00}, {0x10, 0x1F}, {0x11, 0x7F},
    {0x00, 0x80}, {0x01, 0x3F},                                  // klokken aan, MCLK van de pin
    {0x02, 0x00}, {0x03, 0x10}, {0x04, 0x20}, {0x05, 0x00},      // MCLK = 256 x fs
    {0x06, 0x03}, {0x07, 0x00}, {0x08, 0xFF},
    {0x09, 0x0C}, {0x0A, 0x0C},                                  // I2S, 16 bit
    {0x0D, 0x01}, {0x0E, 0x02}, {0x12, 0x00}, {0x13, 0x10},      // DAC en uitgang aan
    {0x1B, 0x0A}, {0x1C, 0x6A}, {0x37, 0x08}, {0x32, 0xBF},      // DAC-volume 0 dB
  };
  bool ok = true;
  for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
    ok &= lgfx::i2c::writeRegister8(port, 0x18, seq[i][0], seq[i][1], 0, 400000).has_value();
    if (i == 0) delay(20);
  }
  return ok;
}

static void beepWrite(int hz, float amp, int n) {              // hz 0 = stilte; zachte in- en uitloop tegen tikken
  static int16_t buf[240 * 2];
  const int ramp = BEEP_RATE / 200;                             // 5 ms
  float ph = 0, dp = 2 * (float)PI * hz / BEEP_RATE;
  for (int i = 0; i < n;) {
    int k = 0;
    for (; k < 240 && i < n; k++, i++) {
      float e = fminf(1.0f, fminf(i, n - 1 - i) / (float)ramp);
      int16_t s = hz ? (int16_t)(sinf(ph) * amp * e) : 0;
      ph += dp; if (ph > 2 * (float)PI) ph -= 2 * (float)PI;
      buf[k * 2] = buf[k * 2 + 1] = s;
    }
    beepI2s.write((uint8_t*)buf, k * 4);
  }
}

static void beepTask(void*) {
  bool on = false; uint32_t onAt = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, on ? pdMS_TO_TICKS(200) : portMAX_DELAY);
    const bool play = beepReq; beepReq = false;
    const bool armed = beepArmT && millis() - beepArmT < AMP_HOLD_MS;
    if ((play || armed) && !on) { digitalWrite(PIN_AMP_EN, LOW); on = true; onAt = millis(); }
    if (play) {
      uint32_t up = millis() - onAt;
      if (up < AMP_WARM_MS) beepWrite(0, 0, BEEP_RATE / 1000 * (AMP_WARM_MS - up));   // alleen als hij nog niet klaarstond
      float v = constrain((int)beepVol, 1, 10) / 10.0f;
      beepWrite(beepHz, 32000 * v * sqrtf(v), BEEP_RATE / 1000 * BEEP_MS);
      beepWrite(0, 0, BEEP_RATE / 12);                          // stilte tot de DMA-buffer leeg is
    }
    if (on && !(beepArmT && millis() - beepArmT < AMP_HOLD_MS)) { digitalWrite(PIN_AMP_EN, HIGH); on = false; }   // uit: geen ruis
  }
}

static bool beepBegin(int i2cPort) {
  pinMode(PIN_AMP_EN, OUTPUT); digitalWrite(PIN_AMP_EN, HIGH);
  beepI2s.setPins(PIN_I2S_BCLK, PIN_I2S_LRC, PIN_I2S_DOUT, -1, PIN_I2S_MCLK);
  if (!beepI2s.begin(I2S_MODE_STD, BEEP_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) return false;
  if (!beepCodecInit(i2cPort)) return false;
  return xTaskCreatePinnedToCore(beepTask, "beep", 3072, nullptr, 4, &beepTaskH, 0) == pdPASS;
}
static void beepPlay(int hz, int vol) {
  if (!beepTaskH) return;
  beepHz = hz; beepVol = vol; beepReq = true;
  xTaskNotifyGive(beepTaskH);
}
// versterker alvast aanzetten: het schakelpunt komt eraan, het piepje moet dan meteen klinken
static void beepArm() {
  if (!beepTaskH) return;
  bool first = !beepArmT || millis() - beepArmT > 500;
  if (first) { beepArmT = millis() | 1; xTaskNotifyGive(beepTaskH); }
}
