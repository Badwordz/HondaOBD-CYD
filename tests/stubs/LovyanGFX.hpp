#pragma once
// Host stand-in for <LovyanGFX.hpp>: the REAL LovyanGFX sprite, drawing and font code, with a mock panel.
// Screens rendered by the tests are therefore pixel-for-pixel what the sketch sends to the display.
#include <lgfx/v1/LGFX_Sprite.hpp>
#include "Arduino.h"
#include <string>
#include <vector>

extern uint16_t g_screen[320 * 240];
#define SPI2_HOST 1
#define SPI_DMA_CH_AUTO 3
namespace lgfx { inline namespace v1 {
struct Bus_SPI { struct config_t { int spi_host, spi_mode, freq_write, freq_read, dma_channel, pin_sclk, pin_mosi, pin_miso, pin_dc; bool use_lock, spi_3wire; }; config_t config() { return config_t(); } void config(const config_t&) {} };
struct Light_PWM { struct config_t { int pin_bl, freq, pwm_channel; bool invert; }; config_t config() { return config_t(); } void config(const config_t&) {} };
struct MockPanel { struct config_t { int pin_cs, pin_rst, pin_busy, panel_width, panel_height, offset_x, offset_y, offset_rotation; bool readable, invert, rgb_order, dlen_16bit, bus_shared; }; config_t config() { return config_t(); } void config(const config_t&) {} void setBus(Bus_SPI*) {} void setLight(Light_PWM*) {} };
struct Panel_ILI9341 : MockPanel {}; struct Panel_ST7789 : MockPanel {};
struct LGFXMockDevice { int br = 0; void setPanel(MockPanel*) {} bool init() { return true; } void setRotation(int) {} void startWrite() {} void endWrite() {} void setBrightness(int b) { br = b; } void sleep() {} };
}}
#define LGFX_Device LGFXMockDevice
struct TestSprite : public lgfx::LGFX_Sprite { TestSprite() {} TestSprite(lgfx::LGFXMockDevice*) {} 
  void pushSprite(int, int y) { const uint16_t* p = (const uint16_t*)getBuffer(); for (int i = 0; i < 320 * 24; i++) g_screen[y * 320 + i] = __builtin_bswap16(p[i]); } };
#define LGFX_Sprite TestSprite
