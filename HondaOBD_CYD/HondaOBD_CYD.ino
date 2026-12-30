/*
 * ===========================================================================
 *  HondaOBD Dash  -  OBD-II dashboard for the 2.8" "Cheap Yellow Display" (ESP32-2432S028)
 *                    and for the Hosyond 2.8" ESP32-S3 display (LCDWIKI ES3C28P, with speaker)
 *  Made for a 1999 Honda Civic EJ9 (ISO 9141-2 / K-line), works with any car
 *  that an ELM327 adapter can talk to.
 *  https://github.com/Badwordz/HondaOBD-CYD      MIT License
 * ===========================================================================
 *  Arduino IDE + esp32 core (Espressif) 3.x
 *    Board:            "ESP32 Dev Module"
 *    Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"  <- needed for Bluetooth
 *  Hosyond ESP32-S3 (chosen automatically when you compile for an ESP32-S3):
 *    Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled, PSRAM: OPI, Flash 16MB,
 *    Partition: "16M Flash (3MB APP/9.9MB FATFS)". Bluetooth LE and Wi-Fi adapters only: the S3 has no classic Bluetooth.
 *  Library: LovyanGFX (lovyan03). SD, FS, BluetoothSerial and BLE are part of the core.
 *
 *  !! CYD: choose your display chip below: TFT_PANEL 1 = ST7789, 2 = ILI9341.
 *
 *  UI language: English by default, Dutch in Settings > Language.
 *  (The comments in this file are in Dutch; the README explains everything in English.)
 *
 *  Controls (touch)
 *    tap right / left half = next / previous page     long press = back to the dashboard
 *    on the dashboard      : long press = next dashboard style
 *    Settings              : tap a group in the menu; at the bottom: back to the menu / next group,
 *                            hold - or + = 10 steps, hold the bottom button twice = defaults
 *    Info                  : long press = calibrate touch (or hold the screen while booting)
 *    Connection            : PIN, SSP, unpair, scan, classic/BLE, rotate display
 *
 *  Display problems?
 *    white or striped/mirrored picture -> other TFT_PANEL
 *    looks like a negative             -> TFT_INVERT        red and blue swapped -> TFT_SWAP_RB
 *    touch is mirrored                 -> calibrate, or TOUCH_FLIP_X / TOUCH_FLIP_Y
 *
 *  SD card (FAT32): one CSV per trip in /HondaOBD. The firmware never formats a card.
 * ===========================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <vector>
#include <algorithm>
#include <stdarg.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <FS.h>
#include <SD.h>
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define BOARD_S3 1          // Hosyond 2.8" ESP32-S3 (ES3C28P)
#else
  #define BOARD_S3 0          // CYD ESP32-2432S028
#endif
#if BOARD_S3
  #include <WiFi.h>
  #include "driver/rtc_io.h"
  #include "esp_heap_caps.h"
  #include "s3_beep.h"        // schakelpiepje
#else
  #include <BluetoothSerial.h>
  #include "bt_pin.h"
#endif
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLEAdvertisedDevice.h>
#include <Preferences.h>
#if !BOARD_S3
  #include "esp_gap_bt_api.h"
  #include "esp_spp_api.h"
  #include "esp_bt.h"
#endif
#include "esp_sleep.h"
#include "driver/gpio.h"
#if __has_include("logo.h")
  #include "logo.h"           // optioneel: eigen logo voor de schermbeveiliging (zie logo.h)
#endif
#ifndef HAS_LOGO
  #define HAS_LOGO 0
#endif
#include "cyd_types.h"
#include "aafonts.h"        // zachte (anti-aliased) lettertypes, zelfde maten als FreeSans

#if !BOARD_S3 && !defined(CONFIG_BT_CLASSIC_ENABLED) && !defined(CONFIG_BT_SPP_ENABLED)
  #error "Klassieke Bluetooth niet beschikbaar: kies board 'ESP32 Dev Module'."
#endif

#pragma GCC optimize("O3", "fast-math")     // zachte randen = veel rekenwerk; let op: isnan() werkt hiermee niet
#define NO_VAL   (-1e9f)                    // "geen waarde" in een ritbestand

// ---------------------------------------------------------------- CHX
#define DEF_PIN        "6789"
#define FW_VERSION     "1.1.1"
// Vast adres van je dongle (mag leeg blijven): hij wordt op naam gezocht en daarna onthouden.
const uint8_t DEF_MAC[6] = {0, 0, 0, 0, 0, 0};
#define DEF_SSP        false
static const char* PIN_CHOICES[] = {"6789", "1234", "0000", "1111"};

// ---------------------------------------------------------------- auto
#define RPM_MAX        8000.0f  // schaal tot 8000, zoals de toerenteller van de D14
#define HARD_THROTTLE  55.0f
#define HARD_LOAD      80.0f
#define ECO_UP_RPM     2800.0f
#define ECO_DOWN_RPM   1400.0f
#define ECO_MAX_THR    35.0f
#define ECO_MIN_SPEED  15.0f
#define ECO_HOLD_MS    1500
#define PEAK_HOLD_MS   2500     // piekmarkering blijft zo lang staan...
#define PEAK_FALL      3.0f     // ...en zakt daarna met zoveel toeren per ms terug
#define BL_SAVER       12       // helderheid tijdens de schermbeveiliging
#define GEAR_TOL       0.12f    // maximaal 12 % verschil, anders "-" (koppeling in / schakelen)
// ---- Instelbaar op het scherm (pagina "Instellingen"), bewaard in het flashgeheugen.
//      Dit zijn de beginwaarden; "lang drukken op Groep" zet alles hierop terug.
static float setRedZone   = 5500;                             // rode zone op de klokken (rpm)
static float setShift[5]  = {5200, 5400, 5600, 5800, 5800};   // schakellamp per versnelling (rpm)
static float setShiftDef  = 5500;                             // schakellamp als de versnelling onbekend is
static float setColdTemp  = 60;     // koude motor: onder deze temperatuur...
static float setColdRpm   = 4000;   // ...waarschuwen boven dit toerental
static float setHotTemp   = 105;    // te heet vanaf (rood)
static float setBattLow   = 12.8f;  // accu-lampje: motor draait en spanning lager...
static float setBattHigh  = 15.0f;  // ...of hoger dan dit
static float setBlMax     = 255;    // helderheid overdag
static float setBlMin     = 35;     // helderheid in het donker
static float setDimAuto   = 1;      // 1 = automatisch dimmen met de lichtsensor
static float setLdrBright = 40;     // sensorwaarde bij daglicht (zie pagina Info)
static float setLdrDark   = 700;    // sensorwaarde in het donker
static float setSaverMin  = 10;     // schermbeveiliging na zoveel minuten zonder draaiende motor
static float setDisp      = 1.40f;  // cilinderinhoud (liter), EJ9 1.4i = 1396 cc
static float setVE        = 80;     // vulgraad (%): correctiefactor voor het verbruik
static float setFuelPrice = 1.95f;  // benzineprijs per liter (euro)
static float setTankL     = 45;     // tankinhoud (liter)
static float setSvcOil    = 10000;  // onderhoudsintervallen in km (zie je onderhoudsboekje)
static float setSvcAir    = 30000;
static float setSvcPlug   = 40000;
static float setSvcBelt   = 100000;
static float setBeep      = 1;      // Hosyond: piepje op het schakelmoment
static float setBeepVol   = 10;     // volume 1-10
static float setBeepHz    = 1800;   // toonhoogte
static float setSweep     = 1;      // 1 = gauge sweep bij het opstarten
static float setDynoKg    = 1100;   // dyno: gewicht auto + bestuurder (kg)
static float setCdA       = 0.62f;  // dyno: luchtweerstand Cw x frontaal opp. (m2), EJ9 ~0,32 x 1,9
static float setCrr       = 0.013f; // dyno: rolweerstand
static float setLoss      = 15;     // dyno: aandrijfverlies (%) om naar motorvermogen te rekenen
// Banden: de ECU rekent de snelheid uit voor de fabrieksband. Met een andere maat klopt
// die niet meer; de echte snelheid = ECU-snelheid x (omtrek eigen band / omtrek fabrieksband).
static float setSleepMin = 15;     // slapen na zoveel minuten zonder draaiende motor of aanraking (0 = nooit)
static float setWakeSec  = 90;     // tijdens het slapen elke zoveel seconden kijken of de motor draait (0 = alleen aanraken)
static float setWakeV    = 13.2f;  // accuspanning vanaf waar de motor draait (dynamo laadt)
static float setTyW = 195, setTyH = 50, setTyR = 15;   // eigen banden: 195/50 R15 (VTi-velgen)
static float setStW = 175, setStH = 65, setStR = 14;   // fabrieksmaat EJ9 waar de ECU van uitgaat
// Versnellingsindicator: km/h per 1000 toeren in elke versnelling, in ECU-snelheid
// (dus voor de fabrieksband 175/65R14; de bandmaat maakt voor de herkenning niet uit,
// omdat de ECU de snelheid in de versnellingsbak meet). Tik op de waarde om te meten.
static float KMH_PER_1000[5] = {8.3f, 15.4f, 23.1f, 29.8f, 38.6f};

#define RPM_SHIFT      setRedZone
#define SHIFT_RPM      currentShiftRpm()
#define COOLANT_HOT    setHotTemp
#define COLD_TEMP      setColdTemp
#define COLD_RPM       setColdRpm
#define SAVER_MS       ((uint32_t)(setSaverMin * 60000.0f))
#define BL_MAX         ((int)setBlMax)
#define BL_MIN         ((int)setBlMin)
#define LDR_BRIGHT     ((int)setLdrBright)
#define LDR_DARK       ((int)setLdrDark)
float currentShiftRpm();
#define TEMP_BAR_MIN   40.0f    // motortemperatuurbalk: leeg bij 40 graden
#define TEMP_BAR_MAX   120.0f   //                       vol bij 120 graden

// ---------------------------------------------------------------- scherm / touch
#define SCREEN_ROT     (BOARD_S3 ? 1 : 3)  // standaard: 1 = liggend; 3 = 180 graden gedraaid.
                                // Op het scherm te wisselen met de knop "Draai" (pagina Verbinding).
#define TFT_INVERT     0        // 1 als de kleuren een negatief lijken
#define TFT_SWAP_RB    0        // 1 als rood en blauw verwisseld zijn
#define TFT_SPI_HZ     80000000 // ST7789: 80 MHz; bij strepen: 40000000 (ILI9341: zie ILI_SPI_HZ)
#define DUAL_CORE      1        // 0 = alles op 1 core tekenen (om een crash uit te sluiten)
#define USE_SD         1        // 0 = SD-kaart niet gebruiken (om een crash uit te sluiten)
#define FRAME_MS       16       // minimaal 16 ms per beeld = maximaal ~60 beelden per seconde
#define TFT_USE_DMA    0        // 1 = DMA (sneller), alleen als het beeld dan goed blijft
#define GRAD_DITHER    0        // 1 = pixelpatroon tegen trapjes in het verloop
#define GRAD_TOP       12       // grijswaarde bovenaan (bijna zwart)
#define GRAD_BOT       120      // grijswaarde onderaan (hoger = lichter, maar witte tekst wordt minder leesbaar)
#define TEXT_SHADOW    1        // donkere schaduw achter grote cijfers, voor leesbaarheid
#define TS_MINX        200
#define TS_MAXX        3700
#define TS_MINY        240
#define TS_MAXY        3800
#define TOUCH_FLIP_X   0
#define TOUCH_FLIP_Y   0
#define TOUCH_MIN_Z    400
#define LED_SHIFT      1        // RGB-ledje achterop knippert rood bij de schakellamp
#define LED_RPM        1        // RGB-ledje brandt geel: van zacht (stationair) naar fel (schakelpunt)
#define LED_IDLE_LVL   30       // helderheid van het geel net boven stationair (0-255)
#define LED_RED_LVL    140      // Honda-rood bij stationair of motor uit (0-255)
#define LED_BLEND_RPM  500      // over zoveel toeren gaat rood vloeiend over in geel
#define LED_IDLE_RPM   1200     // tot dit toerental: vaste stationair-helderheid
#define LED_G_RATIO    0.22f    // groen-led is veel feller dan rood: weinig groen geeft echt geel
                                // (te oranje? hoger, bijv. 0.30; te groen? lager, bijv. 0.15)
#define LED_NC_MAX     160      // geen verbinding: blauw fadet in en uit tot deze helderheid
#define LED_NC_PERIOD  2400     // duur van een keer in- en uitfaden (ms)

// ---------------------------------------------------------------- pinnen CYD
#if BOARD_S3
#define PIN_TFT_SCLK   12
#define PIN_TFT_MISO   -1
#define PIN_TFT_MOSI   11
#define PIN_TFT_CS     10
#define PIN_TFT_DC     46
#define PIN_TFT_BL     45
#define PIN_T_SDA      16       // FT6336-touch en ES8311-codec delen deze I2C-bus
#define PIN_T_SCL      15
#define PIN_T_IRQ      17
#define PIN_T_RST      18
#define TOUCH_I2C      1
#define PIN_SD_SCK     38       // de kaart wordt via SPI gelezen (CMD = MOSI, D0 = MISO, D3 = CS)
#define PIN_SD_MISO    39
#define PIN_SD_MOSI    40
#define PIN_SD_CS      47
#define PIN_LED_RGB    42       // WS2812
#else
#define PIN_TFT_SCLK   14
#define PIN_TFT_MISO   12
#define PIN_TFT_MOSI   13
#define PIN_TFT_CS     15
#define PIN_TFT_DC     2
#define PIN_TFT_BL     21
#define PIN_T_CLK      25
#define PIN_T_MISO     39
#define PIN_T_MOSI     32
#define PIN_T_CS       33
#define PIN_T_IRQ      36
#define PIN_LDR        34       // lichtsensor
#define PIN_SD_SCK     18
#define PIN_SD_MISO    19
#define PIN_SD_MOSI    23
#define PIN_SD_CS      5
#define PIN_LED_R      4        // RGB-led, actief laag
#define PIN_LED_G      16
#define PIN_LED_B      17
#endif

// ---------------------------------------------------------------- kleuren (RGB565)
static constexpr uint16_t C_BLACK  = 0x0000;
static constexpr uint16_t C_WHITE  = 0xFFFF;
static constexpr uint16_t C_TEXT   = 0xD69A;   // gewone tekst en waarden: gedempt wit
static constexpr uint16_t C_GREY   = 0x94B2;   // labels en eenheden
static constexpr uint16_t C_HINT   = 0x8C71;   // kleine hulpteksten
static constexpr uint16_t C_HONDA  = 0xD000;   // Honda-rood
static constexpr uint16_t C_HONDA_DK = 0x6000; // donker Honda-rood
static constexpr uint16_t C_DKGREY = 0x18E3;   // kaders, kopbalk
static constexpr uint16_t C_PANEL  = 0x10A2;   // knoppen
static constexpr uint16_t C_RED    = 0xF800;
static constexpr uint16_t C_ACCENT = 0xE0A3;   // Honda-achtig rood
static constexpr uint16_t C_GREEN  = 0x07E0;
static constexpr uint16_t C_YELLOW = 0xFFE0;
static constexpr uint16_t C_CYAN   = 0x07FF;
static constexpr uint16_t C_ORANGE = 0xFD20;

#define W     320
#define H     240
#define BAND  24            // 10 stroken van 24 regels; 2 buffers samen 30 KB (net zoveel als 1 strook van 48)

// ---------------------------------------------------------------- LovyanGFX-instelling voor de CYD 2-USB
// Er zijn CYD's met een ST7789-scherm (2-USB) en met een ILI9341 (oudere CYD, sommige
// ESP32-S/-32E-bordjes). Welke erop zit wordt bij het opstarten uitgelezen (tftDetect).
#if BOARD_S3
  #undef TFT_PANEL
  #define TFT_PANEL    2        // ILI9341V (IPS)
#endif
#ifndef TFT_PANEL
#define TFT_PANEL      2        // 1 = ST7789, 2 = ILI9341, 0 = auto-detect (does not work on every board)
#endif
#define ILI_SPI_HZ     40000000 // ILI9341: 40 MHz (80 MHz geeft vervormd beeld); nog storing? probeer 27000000
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789  _panel;
  lgfx::Panel_ILI9341 _ili;
  lgfx::Bus_SPI      _bus;
  lgfx::Light_PWM    _light;
#if BOARD_S3
  lgfx::Touch_FT5x06 _touch;             // FT6336 heeft dezelfde registers
#endif
public:
  bool isIli = false;
  void useIli9341() {                     // vóór init() aanroepen
    auto b = _bus.config();
    b.freq_write = ILI_SPI_HZ;            // ILI9341 is trager dan de ST7789
    _bus.config(b);
    auto c = _panel.config();
    c.invert = BOARD_S3;                  // ILI9341: niet inverteren, behalve het IPS-scherm van de Hosyond
    _ili.config(c);
    _ili.setBus(&_bus);
    _ili.setLight(&_light);
#if BOARD_S3
    auto t = _touch.config();
    t.x_min = 0; t.x_max = 239; t.y_min = 0; t.y_max = 319;
    t.pin_int = PIN_T_IRQ; t.pin_rst = PIN_T_RST; t.bus_shared = true; t.offset_rotation = 2;
    t.i2c_port = TOUCH_I2C; t.i2c_addr = 0x38; t.pin_sda = PIN_T_SDA; t.pin_scl = PIN_T_SCL; t.freq = 400000;
    _touch.config(t);
    _ili.setTouch(&_touch);
#endif
    setPanel(&_ili);
    isIli = true;
  }
  LGFX() {
    { auto c = _bus.config();
      c.spi_host = SPI2_HOST;            // HSPI
      c.spi_mode = 0;
      c.freq_write = TFT_SPI_HZ;
      c.freq_read  = 16000000;
      c.spi_3wire = false;
      c.use_lock = true;
#if TFT_USE_DMA
      c.dma_channel = SPI_DMA_CH_AUTO;
#else
      c.dma_channel = 0;                 // geen DMA: buffer is direct weer vrij
#endif
      c.pin_sclk = PIN_TFT_SCLK; c.pin_mosi = PIN_TFT_MOSI; c.pin_miso = PIN_TFT_MISO; c.pin_dc = PIN_TFT_DC;
      _bus.config(c);
      _panel.setBus(&_bus); }
    { auto c = _panel.config();
      c.pin_cs = PIN_TFT_CS; c.pin_rst = -1; c.pin_busy = -1;
      c.panel_width = 240; c.panel_height = 320;
      c.offset_x = 0; c.offset_y = 0; c.offset_rotation = 0;
      c.readable = false;
      c.invert = TFT_INVERT;
      c.rgb_order = TFT_SWAP_RB;
      c.dlen_16bit = false;
      c.bus_shared = false;
      _panel.config(c); }
    { auto c = _light.config();
      c.pin_bl = PIN_TFT_BL; c.invert = false; c.freq = 12000; c.pwm_channel = 7;
      _light.config(c);
      _panel.setLight(&_light); }
    setPanel(&_panel);
  }
};

LGFX lcd;

LGFX_Sprite sprA(&lcd);                  // tekenstrook voor core 1 (even stroken)
LGFX_Sprite sprB(&lcd);                  // tekenstrook voor core 0 (oneven stroken)
// Elke taak tekent in zijn eigen strook: cv en Y0 zijn per taak (thread-local).
static __thread LGFX_Sprite* curSpr = nullptr;
static __thread int curY0 = 0;
static __thread uint8_t layer = 3;            // wat er nu getekend wordt: 1 = alleen het vaste deel, 2 = alleen het bewegende, 3 = alles
#define STAT if (layer & 1)
#define DYN  if (layer & 2)
static __thread uint16_t* curBuf = nullptr;   // ruwe pixels van de huidige strook (bytes verwisseld, zoals het scherm ze wil)
#define cv (*curSpr)
#if BOARD_S3
#define SD_SPI_BUS HSPI
#else
#define SD_SPI_BUS VSPI
#endif
SPIClass sdSPI(SD_SPI_BUS);                    // SD-kaart op de hardware-SPI
static uint8_t screenRot = SCREEN_ROT;   // wordt bewaard in het flashgeheugen
#define Y0 curY0                         // bovenkant van de strook die nu getekend wordt
static volatile uint32_t frameMs = 0;
static volatile uint32_t frameTook = 0, obdReads = 0;   // voor de pagina Info
static float obdRate = 0;    // 1 tijdstip per beeld, zodat beide cores hetzelfde tekenen
#define YY(y) ((y) - Y0)
Preferences prefs;

typedef const lgfx::IFont* Font;
#define F_9    (&fonts::FreeSans9pt7b)
#define F_12   (&fonts::FreeSans12pt7b)
#define F_B9   (&fonts::FreeSansBold9pt7b)
#define F_B12  (&fonts::FreeSansBold12pt7b)
#define F_B18  (&fonts::FreeSansBold18pt7b)
#define F_B24  (&fonts::FreeSansBold24pt7b)

// ===========================================================================
//  PID-tabel (mode 01)
// ===========================================================================
#define PSEUDO_VBAT 0x100
#define A ((float)d[0])
#define B ((float)d[1])
#define DECFN(expr) [](const uint8_t* d) -> float { return (expr); }

static const PidDef PIDS[] = {
  {0x01, "MIL-status",     "",     1, 0, DECFN(A)},                 // bit 7 = storingslamp aan
  {0x04, "Motorbelasting", "%",    1, 0, DECFN(A * 100 / 255)},
  {0x05, "Koelvloeistof",  "*C",   1, 0, DECFN(A - 40)},
  {0x06, "Korte trim B1",  "%",    1, 1, DECFN((A - 128) * 100 / 128)},
  {0x07, "Lange trim B1",  "%",    1, 1, DECFN((A - 128) * 100 / 128)},
  {0x08, "Korte trim B2",  "%",    1, 1, DECFN((A - 128) * 100 / 128)},
  {0x09, "Lange trim B2",  "%",    1, 1, DECFN((A - 128) * 100 / 128)},
  {0x0A, "Brandstofdruk",  "kPa",  1, 0, DECFN(A * 3)},
  {0x0B, "Inlaatdruk",     "kPa",  1, 0, DECFN(A)},
  {0x0C, "Toerental",      "rpm",  2, 0, DECFN((A * 256 + B) / 4)},
  {0x0D, "Snelheid",       "km/h", 1, 0, DECFN(A)},
  {0x0E, "Ontsteking",     "*",    1, 1, DECFN(A / 2 - 64)},
  {0x0F, "Inlaatlucht",    "*C",   1, 0, DECFN(A - 40)},
  {0x10, "Luchtmassa",     "g/s",  2, 1, DECFN((A * 256 + B) / 100)},
  {0x11, "Gasklep",        "%",    1, 0, DECFN(A * 100 / 255)},
  {0x14, "Lambda B1S1",    "V",    2, 2, DECFN(A / 200)},
  {0x15, "Lambda B1S2",    "V",    2, 2, DECFN(A / 200)},
  {0x16, "Lambda B1S3",    "V",    2, 2, DECFN(A / 200)},
  {0x18, "Lambda B2S1",    "V",    2, 2, DECFN(A / 200)},
  {0x1F, "Looptijd",       "s",    2, 0, DECFN(A * 256 + B)},
  {0x21, "Km met MIL",     "km",   2, 0, DECFN(A * 256 + B)},
  {0x2F, "Tankinhoud",     "%",    1, 0, DECFN(A * 100 / 255)},
  {0x30, "Warm-ups",       "x",    1, 0, DECFN(A)},
  {0x31, "Km na wissen",   "km",   2, 0, DECFN(A * 256 + B)},
  {0x33, "Luchtdruk",      "kPa",  1, 0, DECFN(A)},
  {0x3C, "Kat temp B1",    "*C",   2, 0, DECFN((A * 256 + B) / 10 - 40)},
  {0x42, "ECU spanning",   "V",    2, 2, DECFN((A * 256 + B) / 1000)},
  {0x43, "Abs. belasting", "%",    2, 0, DECFN((A * 256 + B) * 100 / 255)},
  {0x44, "Lambda gevr.",   "",     2, 3, DECFN((A * 256 + B) / 32768)},
  {0x45, "Rel. gasklep",   "%",    1, 0, DECFN(A * 100 / 255)},
  {0x46, "Buitentemp",     "*C",   1, 0, DECFN(A - 40)},
  {0x4D, "Tijd met MIL",   "min",  2, 0, DECFN(A * 256 + B)},
  {0x4E, "Tijd na wissen", "min",  2, 0, DECFN(A * 256 + B)},
  {0x5C, "Olietemp",       "*C",   1, 0, DECFN(A - 40)},
  {0x5E, "Verbruik",       "L/h",  2, 1, DECFN((A * 256 + B) / 20)},
  {PSEUDO_VBAT, "Accu (ELM)", "V", 0, 1, nullptr},
};
#undef A
#undef B
#undef DECFN
static const int NUM_PIDS = sizeof(PIDS) / sizeof(PIDS[0]);

// ---------------------------------------------------------------- taal
// LET OP: LG() moet de eerste functie in dit bestand blijven. De Arduino IDE zet zijn functiedeclaraties
// er vlak voor, en daar moeten Font en PidDef al bekend zijn.
// Standaard Engels; Nederlands te kiezen bij Instellingen > "Language / Taal".
// LG("nl", "en") kiest de tekst; tr() vertaalt de teksten uit de tabellen (PID's, instellingen, ...).
static float setLang = 0;               // 0 = English, 1 = Nederlands
static inline const char* LG(const char* nl, const char* en) { return setLang > 0.5f ? nl : en; }
static const char* const DICT[][2] = {
  {"Taal", "Language"},
  {"Geluid", "Sound"},
  {"Schakelpiep", "Shift beep"},
  {"Volume", "Volume"},
  {"Toonhoogte", "Pitch"},
  {"MIL-status", "MIL status"},
  {"Motorbelasting", "Engine load"},
  {"Koelvloeistof", "Coolant"},
  {"Korte trim B1", "Short trim B1"},
  {"Lange trim B1", "Long trim B1"},
  {"Korte trim B2", "Short trim B2"},
  {"Lange trim B2", "Long trim B2"},
  {"Brandstofdruk", "Fuel pressure"},
  {"Inlaatdruk", "Manifold press."},
  {"Toerental", "Engine speed"},
  {"Snelheid", "Speed"},
  {"Ontsteking", "Ignition"},
  {"Inlaatlucht", "Intake air"},
  {"Luchtmassa", "Air mass"},
  {"Gasklep", "Throttle"},
  {"Looptijd", "Run time"},
  {"Km met MIL", "Km with MIL"},
  {"Tankinhoud", "Fuel level"},
  {"Km na wissen", "Km since clear"},
  {"Luchtdruk", "Barometer"},
  {"Kat temp B1", "Cat temp B1"},
  {"ECU spanning", "ECU voltage"},
  {"Abs. belasting", "Abs. load"},
  {"Lambda gevr.", "Lambda target"},
  {"Rel. gasklep", "Rel. throttle"},
  {"Buitentemp", "Ambient temp"},
  {"Tijd met MIL", "Time with MIL"},
  {"Tijd na wissen", "Time since clear"},
  {"Olietemp", "Oil temp"},
  {"Verbruik", "Fuel use"},
  {"Accu (ELM)", "Battery (ELM)"},
  {"kanaal 1, met PIN", "channel 1, with PIN"},
  {"kanaal 1, zonder beveiliging", "channel 1, no security"},
  {"via SDP, met PIN", "via SDP, with PIN"},
  {"Klassiek", "Classic"},
  {"Brandstof", "Fuel"},
  {"Onderhoud", "Maintenance"},
  {"Schakelpunten", "Shift points"},
  {"Motor en tank", "Engine & fuel"},
  {"Tankgrootte", "Tank size"},
  {"Waarschuwing", "Warnings"},
  {"Scherm", "Display"},
  {"Versnellingen", "Gear ratios"},
  {"Banden", "Tyres"},
  {"Slapen", "Sleep"},
  {"1e versnelling", "1st gear"},
  {"2e versnelling", "2nd gear"},
  {"3e versnelling", "3rd gear"},
  {"4e versnelling", "4th gear"},
  {"5e versnelling", "5th gear"},
  {"Zonder versn.", "Unknown gear"},
  {"Rode zone vanaf", "Redline from"},
  {"Koud onder", "Cold below"},
  {"Koud: max rpm", "Cold: max rpm"},
  {"Te heet vanaf", "Too hot from"},
  {"Accu laag", "Battery low"},
  {"Accu hoog", "Battery high"},
  {"Helderheid dag", "Brightness day"},
  {"Helderheid nacht", "Brightn. night"},
  {"Auto dimmen", "Auto dimming"},
  {"Licht: dag", "Light: day"},
  {"Licht: nacht", "Light: night"},
  {"Schermbeveil.", "Screensaver"},
  {"Cilinderinhoud", "Engine size"},
  {"Vulgraad", "Vol. efficiency"},
  {"Benzineprijs", "Fuel price"},
  {"Olie + filter", "Oil + filter"},
  {"Luchtfilter", "Air filter"},
  {"Bougies", "Spark plugs"},
  {"Distributieriem", "Timing belt"},
  {"Gewicht + bestuur.", "Car + driver"},
  {"Luchtweerst. CdA", "Drag area CdA"},
  {"Rolweerstand", "Rolling resist."},
  {"Aandrijfverlies", "Driveline loss"},
  {"Band breedte", "Tyre width"},
  {"Band hoogte", "Tyre profile"},
  {"Velgmaat", "Rim size"},
  {"Fabriek breedte", "Stock width"},
  {"Fabriek hoogte", "Stock profile"},
  {"Fabriek velg", "Stock rim"},
  {"Slapen na", "Sleep after"},
  {"Wekcontrole elke", "Wake check every"},
  {"Motor draait vanaf", "Engine runs from"},
  {"Olie", "Oil"},
  {"Distr.riem", "Timing belt"},
  {"Lambdasonde", "O2 sensor"},
  {"Onderdelen", "Components"},
  {"Katalysator", "Catalyst"},
  {"Verw. kat.", "Heated cat."},
  {"Verdamping", "EVAP"},
  {"Sec. lucht", "Second. air"},
  {"Airco", "A/C"},
  {"Sondeverw.", "O2 heater"},
  {"CRX digitaal", "CRX digital"},
};
static inline const char* tr(const char* nl) {
  if (setLang > 0.5f) return nl;
  for (auto& d : DICT) if (!strcmp(d[0], nl)) return d[1];
  return nl;
}

static inline float tyreDiam(float w, float h, float r) { return r * 25.4f + 2.0f * w * h / 100.0f; }   // mm
static inline float tyreFactor() {
  float f = tyreDiam(setTyW, setTyH, setTyR) / tyreDiam(setStW, setStH, setStR);
  return constrain(f, 0.8f, 1.2f);
}
const PidDef* findPid(uint16_t pid) {
  for (int i = 0; i < NUM_PIDS; i++) if (PIDS[i].pid == pid) return &PIDS[i];
  return nullptr;
}

// ---------------------------------------------------------------- toestand
static bool     supported[0x101];
static float    vals[0x101];
static uint32_t valTime[0x101];
static volatile bool elmReady = false;
static bool     isCan = false;
static String   elmVersion, protoName;
static bool     elmOne = false;          // dongle snapt "010C1": na 1 antwoord meteen terug (sneller)

static std::vector<Page> pages;
static int  pageIdx = 0;
static int  rr = 0;

static String   dtcs[16];
static int      dtcCount = 0;
static bool     dtcValid = false, dtcNeedRead = true, dtcConfirm = false;
static bool     milOn = false;
static String   dtcMsg;

static String   connStatus;
static uint16_t connColor = C_GREY;
static uint32_t lastConnTry = 0, connInterval = 3000, lastDraw = 0;

static SemaphoreHandle_t mtx = nullptr;
#define LOCK()   xSemaphoreTakeRecursive(mtx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGiveRecursive(mtx)
static volatile bool clearReq = false, bondClearReq = false, scanReq = false;
static uint32_t connHoldUntil = 0;     // na een scan even niet opnieuw verbinden
static volatile bool restartReq = false;
static bool rideEnded = true;
static volatile bool quietBoot = false;   // wakker door de wekker: scherm uit, alleen kijken of de motor draait      // true = bij de volgende verbinding een nieuwe rit
static volatile bool sweepActive = false;   // gauge sweep bij het opstarten loopt
static float gswRpm = 0, gswSpd = 0, gswTmp = 40;
// versnellingsaanduiding (zie "Versnellingsindicator")
static float gearRatio = 0;               // laatst gemeten km/h per 1000 toeren (Info / instellingen)
static volatile int gearShown = 0;        // getoonde versnelling: 0 = geen, -1 = "-", 1..5
static int      gearCand = 0, gearCandN = 0;
static uint32_t gearCandT = 0;
static float    spdPrevV = 0, spdLastV = 0;
static uint32_t spdPrevT = 0, spdLastT = 0;
void obdTask(void*);
void gearSpeedSample(float v, uint32_t t);
void accel3Update(float spd, uint32_t t);
void dynoSample(float rpm, uint32_t t);
void warnLamps(bool& cel, bool& batt);
void updateMax(uint16_t pid, float v);
void accelUpdate(float spd, uint32_t t);
void smoothSample(uint16_t pid, float v, uint32_t t);
void battSample(uint16_t pid, float v, uint32_t t);
bool engineOff();
void accel2Update(float spd, uint32_t t);
void tripUpdate(float spd, uint32_t t);
void tripReset();

void setConn(const String& s, uint16_t c) {
  LOCK();
  bool changed = (s != connStatus);
  connStatus = s; connColor = c;
  UNLOCK();
  if (changed) Serial.println("[status] " + s);
}

// ---------------------------------------------------------------- logboek (voor de verbindingspagina)
#define LOGN 12
static String logL[LOGN];
static int logH = 0, logC = 0;
static SemaphoreHandle_t logMtx = nullptr;

void LOG(const char* fmt, ...) {
  char b[120];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  Serial.println(b);
  if (logMtx && xSemaphoreTake(logMtx, pdMS_TO_TICKS(20)) == pdTRUE) {
    char ts[10]; snprintf(ts, sizeof(ts), "%5lu ", (unsigned long)(millis() / 1000));
    logL[logH] = String(ts) + b;
    logH = (logH + 1) % LOGN;
    if (logC < LOGN) logC++;
    xSemaphoreGive(logMtx);
  }
}

// ===========================================================================
//  Ontvangstbuffer
// ===========================================================================
#define RBSZ 2048
static char rb[RBSZ];
static volatile uint16_t rbHead = 0, rbTail = 0;
static portMUX_TYPE rbMux = portMUX_INITIALIZER_UNLOCKED;

void rbPush(char c) {
  portENTER_CRITICAL(&rbMux);
  uint16_t n = (rbHead + 1) % RBSZ;
  if (n != rbTail) { rb[rbHead] = c; rbHead = n; }
  portEXIT_CRITICAL(&rbMux);
}
bool rbPop(char& c) {
  bool ok = false;
  portENTER_CRITICAL(&rbMux);
  if (rbTail != rbHead) { c = rb[rbTail]; rbTail = (rbTail + 1) % RBSZ; ok = true; }
  portEXIT_CRITICAL(&rbMux);
  return ok;
}
void rbClear() { portENTER_CRITICAL(&rbMux); rbTail = rbHead; portEXIT_CRITICAL(&rbMux); }

// ===========================================================================
//  Bluetooth naar de CHX
// ===========================================================================
#if !BOARD_S3
BluetoothSerial bt;
#endif
extern uint8_t cfgMode;
String  cfgPin;
String  forcedPin;                      // met de PIN-knop gekozen; geldt tot er een verbinding mee gelukt is
static bool macSet(const uint8_t* m) { for (int i = 0; i < 6; i++) if (m[i]) return true; return false; }
bool    cfgSsp;
uint8_t cfgMac[6];
int     bestTry = 0;
// Twee dongles onthouden (twee auto's): 0 = CHX (PIN 6789), 1 = andere OBD-dongle (PIN 1234)
uint8_t slotMac[2][6];
bool    slotHas[2] = {false, false};
String  slotPin[2];
int     lastSlot = 0;
volatile int authResult = -1;

#if !BOARD_S3
struct Attempt { int channel; esp_spp_sec_t sec; const char* desc; };
const Attempt TRIES[] = {
  {1, (esp_spp_sec_t)(ESP_SPP_SEC_AUTHENTICATE | ESP_SPP_SEC_ENCRYPT), "kanaal 1, met PIN"},
  {1, (esp_spp_sec_t)ESP_SPP_SEC_NONE,                                 "kanaal 1, zonder beveiliging"},
  {0, (esp_spp_sec_t)(ESP_SPP_SEC_AUTHENTICATE | ESP_SPP_SEC_ENCRYPT), "via SDP, met PIN"},
};
const int NTRY = sizeof(TRIES) / sizeof(TRIES[0]);

#endif
String macStr(const uint8_t* m) {
  char s[18];
  sprintf(s, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(s);
}

#if !BOARD_S3
void onAuth(boolean ok) {
  authResult = ok ? 1 : 0;
  LOG(ok ? LG("Koppelen gelukt", "Pairing OK") : LG("Koppelen MISLUKT (PIN/methode)", "Pairing FAILED (PIN/method)"));
}
void onConfirm(uint32_t num) {
  LOG(LG("SSP-code %06u bevestigd", "SSP code %06u confirmed"), num);
  bt.confirmReply(true);
}
void sppEvent(esp_spp_cb_event_t ev, esp_spp_cb_param_t* p) {
  switch (ev) {
    case ESP_SPP_DISCOVERY_COMP_EVT: LOG(LG("SDP: status %d, %d kan.", "SDP: status %d, %d ch."), p->disc_comp.status, p->disc_comp.scn_num); break;
    case ESP_SPP_CL_INIT_EVT:        LOG("Start: status %d", p->cl_init.status); break;
    case ESP_SPP_OPEN_EVT:           LOG(LG("Kanaal open: status %d", "Channel open: status %d"), p->open.status); break;
    case ESP_SPP_CLOSE_EVT:          LOG(LG("Gesloten: status %d", "Closed: status %d"), p->close.status); break;
    default: break;
  }
}

#endif   // !BOARD_S3
void clearBonds() {
#if BOARD_S3
  int n = 0;
#else
  int n = esp_bt_gap_get_bond_device_num();
  if (n > 0) {
    esp_bd_addr_t list[16];
    if (n > 16) n = 16;
    esp_bt_gap_get_bond_device_list(&n, list);
    for (int i = 0; i < n; i++) esp_bt_gap_remove_bond_device(list[i]);
  }
#endif
  prefs.remove("try");
  prefs.remove("mac");                              // ook een eerder gevonden adres vergeten
  prefs.remove("mac2"); prefs.remove("pin2"); prefs.remove("slot"); prefs.remove("pinf");
  memcpy(cfgMac, DEF_MAC, 6);
  memcpy(slotMac[0], DEF_MAC, 6); slotHas[0] = macSet(DEF_MAC); slotHas[1] = false; lastSlot = 0;
  slotPin[0] = DEF_PIN; slotPin[1] = "1234";
  bestTry = 0;
  LOG(LG("%d koppeling(en) gewist", "%d pairing(s) cleared"), n);
}

void linkBegin() {
#if BOARD_S3
  cfgMode = prefs.getUChar("btmode", 0);
  if (cfgMode > 2) cfgMode = 0;
  LOG(LG("Zoeken via: %s", "Searching via: %s"), cfgMode == 1 ? "BLE" : cfgMode == 2 ? "Wi-Fi" : "BLE + Wi-Fi");
#else
  cfgPin = prefs.getString("pin", DEF_PIN);
  cfgSsp = prefs.getBool("ssp", DEF_SSP);
  if (prefs.getBytes("mac", cfgMac, 6) != 6) memcpy(cfgMac, DEF_MAC, 6);
  bestTry = prefs.getInt("try", 0);
  if (bestTry < 0 || bestTry >= NTRY) bestTry = 0;
  // slot 0: de CHX (standaardadres), slot 1: de tweede dongle als die al eens verbonden is
  if (prefs.getBytes("mac", slotMac[0], 6) != 6) memcpy(slotMac[0], DEF_MAC, 6);
  slotHas[0] = macSet(slotMac[0]);
  slotPin[0] = prefs.getString("pin", DEF_PIN);
  slotHas[1] = prefs.getBytes("mac2", slotMac[1], 6) == 6;
  slotPin[1] = prefs.getString("pin2", "1234");
  lastSlot = prefs.getUChar("slot", 0) ? 1 : 0;
  if (slotHas[lastSlot]) { memcpy(cfgMac, slotMac[lastSlot], 6); cfgPin = slotPin[lastSlot]; }
  forcedPin = prefs.getString("pinf", "");
  if (forcedPin.length()) cfgPin = forcedPin;
  cfgMode = prefs.getUChar("btmode", 0) ? 1 : 0;

  if (cfgMode == 1) {
    // BLE-modus: klassieke Bluetooth niet starten; BLE start pas bij het verbinden
    LOG(LG("Modus BLE (klassieke Bluetooth uit)", "BLE mode (classic Bluetooth off)"));
    return;
  }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (cfgSsp) bt.enableSSP(); else bt.disableSSP();
#else
  if (cfgSsp) bt.enableSSP();
#endif
  bt.onConfirmRequest(onConfirm);
  bt.onAuthComplete(onAuth);
  bt.register_callback(sppEvent);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  // derde parameter: BLE-geheugen vrijgeven (scheelt tientallen KB; BLE wordt hier niet gebruikt)
  if (!bt.begin("Honda-OBD-CYD", true, true)) LOG(LG("Bluetooth start NIET", "Bluetooth does NOT start"));
#else
  if (!bt.begin("Honda-OBD-CYD", true)) LOG(LG("Bluetooth start NIET", "Bluetooth does NOT start"));
#endif
  if (!cfgSsp) {
    btSetPin(bt, cfgPin.c_str());
  }
  LOG(LG("CHX %s, %s", "Adapter %s, %s"), macStr(cfgMac).c_str(), cfgSsp ? "SSP" : ("PIN " + cfgPin).c_str());
#endif
}

bool nameMatches(String n);
#if !BOARD_S3

// Probeert de drie verbindingsmanieren op een bepaald adres
bool classicTry(uint8_t* mac) {
  for (int k = 0; k < NTRY; k++) {
    if (bondClearReq || restartReq || scanReq) return false;
    int i = (bestTry + k) % NTRY;
    setConn(String("BT: ") + tr(TRIES[i].desc), C_GREY);
    LOG("%s: %s", macStr(mac).c_str(), tr(TRIES[i].desc));
    authResult = -1;
    bool ok = bt.connect(mac, TRIES[i].channel, TRIES[i].sec, ESP_SPP_ROLE_MASTER);
    if (ok && bt.connected(3000)) {
      LOG(LG("CHX verbonden (%s)", "Adapter connected (%s)"), tr(TRIES[i].desc));
      if (i != bestTry) { bestTry = i; prefs.putInt("try", i); }
      return true;
    }
    LOG(LG("  niet gelukt", "  failed"));
    bt.disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));
  }
  return false;
}

// Bekende adapters met hun pincode. Hoe hoger de score, hoe liever (CHX eerst).
// Andere apparaten met OBD/ELM/V-LINK in de naam krijgen score 1 en pincode 1234.
struct AdapterDef { const char* name; const char* pin; int score; };
static const AdapterDef ADAPTERS[] = {
  {"CHX",    "6789", 3},
  {"CBT",    "1234", 2},     // "CBT ELM327"
  {"ELM327", "1234", 2},
  {"OBD2",   "1234", 2},
};
int adapterScore(const String& nm, String& pin) {
  String up = nm; up.toUpperCase(); up.trim();
  if (up == "CHX") { pin = DEF_PIN; return 4; }                       // precies "CHX"
  for (auto& a : ADAPTERS)
    if (up.indexOf(a.name) >= 0) { pin = a.pin; return a.score; }
  if (nameMatches(nm)) { pin = "1234"; return 1; }                     // meest gebruikte standaardcode
  return 0;
}
void useLinkPin(const String& pin) {                                 // pincode voor de volgende koppeling
  if (cfgSsp || pin.length() == 0) return;
  btSetPin(bt, pin.c_str());
}

// ---- zoeken naar CHX en OBD tegelijk: stopt zodra er één opduikt
static volatile bool dscFound = false;
static uint8_t dscMac[6];
static volatile int dscSlot = 0;
static char dscPin[8] = "";
static char dscName[32] = "";
void onDiscover(BTAdvertisedDevice* d) {
  if (dscFound) return;
  uint8_t a[6];
  memcpy(a, *d->getAddress().getNative(), 6);
  String nm = d->haveName() ? String(d->getName().c_str()) : String(""), pin;
  int score = nm.length() ? adapterScore(nm, pin) : 0;
  int slot = -1;
  for (int k = 0; k < 2; k++)                               // een bekend adres telt ook (soms geen naam)
    if (slotHas[k] && memcmp(a, slotMac[k], 6) == 0) { slot = k; pin = slotPin[k]; }
  if (slot < 0 && score == 0) return;                        // geen OBD-apparaat
  if (slot < 0) slot = score >= 3 ? 0 : 1;                   // "CHX" -> slot 0, de rest -> slot 1
  memcpy(dscMac, a, 6); dscSlot = slot;
  strncpy(dscPin, pin.c_str(), sizeof(dscPin) - 1); dscPin[sizeof(dscPin) - 1] = 0;
  strncpy(dscName, nm.length() ? nm.c_str() : "?", sizeof(dscName) - 1); dscName[sizeof(dscName) - 1] = 0;
  dscFound = true;
}
bool classicDiscover(uint32_t ms) {
  dscFound = false;
  setConn(LG("CHX / OBD zoeken...", "Searching adapter..."), C_GREY);
  LOG(LG("Zoeken naar CHX en OBD (max %u s)...", "Searching for OBD adapters (max %u s)..."), (unsigned)(ms / 1000));
  if (!bt.discoverAsync(onDiscover, ms)) { LOG(LG("Zoeken start niet", "Search does not start")); return false; }
  uint32_t t0 = millis();
  while (!dscFound && millis() - t0 < ms + 500 && !bondClearReq && !restartReq && !scanReq) vTaskDelay(pdMS_TO_TICKS(50));
  bt.discoverAsyncStop();
  vTaskDelay(pdMS_TO_TICKS(200));                            // zoeken echt laten stoppen
  if (dscFound) LOG(LG("Gevonden na %u ms: '%s' %s (PIN %s)", "Found after %u ms: '%s' %s (PIN %s)"), (unsigned)(millis() - t0), dscName, macStr(dscMac).c_str(), dscPin);
  return dscFound;
}
// verbinden met een dongle en hem in zijn slot onthouden (adres + pincode)
bool connectSlot(const uint8_t* mac, int slot, const String& knownPin) {
  const String pin = forcedPin.length() ? forcedPin : knownPin;
  useLinkPin(pin);
  if (!classicTry((uint8_t*)mac)) return false;
  LOCK(); memcpy(cfgMac, mac, 6); cfgPin = pin; UNLOCK();   // het scherm leest deze ook
  if (forcedPin.length()) { forcedPin = ""; prefs.remove("pinf"); }
  if (!slotHas[slot] || memcmp(slotMac[slot], mac, 6) != 0 || slotPin[slot] != pin) {
    memcpy(slotMac[slot], mac, 6); slotHas[slot] = true; slotPin[slot] = pin;
    prefs.putBytes(slot ? "mac2" : "mac", mac, 6);
    prefs.putString(slot ? "pin2" : "pin", pin);
    LOG(LG("Onthouden als %s: %s (PIN %s)", "Remembered as %s: %s (PIN %s)"), slot ? LG("tweede dongle", "second adapter") : "CHX", macStr(mac).c_str(), pin.c_str());
  }
  if (lastSlot != slot) { lastSlot = slot; prefs.putUChar("slot", slot); }
  return true;
}
// 1. CHX en OBD tegelijk zoeken, de eerste die opduikt meteen verbinden
// 2. niets gevonden: de bekende adressen proberen (laatst gebruikte eerst)
bool classicConnect() {
  if (classicDiscover(6000)) {
    if (connectSlot(dscMac, dscSlot, String(dscPin))) return true;
  }
  for (int k = 0; k < 2; k++) {
    if (bondClearReq || restartReq || scanReq) return false;
    int sl = (lastSlot + k) % 2;
    if (!slotHas[sl]) continue;
    if (dscFound && memcmp(dscMac, slotMac[sl], 6) == 0) continue;   // net al geprobeerd
    if (connectSlot(slotMac[sl], sl, slotPin[sl])) return true;
  }
  useLinkPin(cfgPin);
  return false;
}
#endif   // !BOARD_S3


// ---------------------------------------------------------------- BLE
// Dongles die met iPhones werken gebruiken Bluetooth LE in plaats van klassiek.
static const char* BLE_NAMES[] = {"CHX", "CBT", "OBD", "ELM", "V-LINK", "VLINK", "IOS", "VEEPEAK", "KONNWEI"};
static bool bleInited = false;
static BLEClient* bleClient = nullptr;
static BLERemoteCharacteristic* bleRx = nullptr;
static BLERemoteCharacteristic* bleTx = nullptr;
static bool bleTxResp = false;
static BLEAdvertisedDevice* bleTarget = nullptr;
static volatile int activeLink = 0;      // 0 = geen, 1 = klassiek, 2 = BLE
static uint8_t deadKind = 0;             // Hosyond: soort die wel verbond maar niet antwoordde
static char linkName[48] = "";           // Hosyond: naam van de adapter waarmee hij verbonden is
uint8_t cfgMode = 0;                     // Hosyond: 0 = automatisch, 1 = BLE, 2 = Wi-Fi. CYD: 0 = klassieke Bluetooth, 1 = BLE (nooit beide: te weinig geheugen)
#if BOARD_S3
static const char* MODE_TXT[] = {"Auto", "BLE", "Wi-Fi"};
#else
static const char* MODE_TXT[] = {"Klassiek", "BLE"};
#endif

static void bleNotify(BLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  for (size_t i = 0; i < len; i++) rbPush((char)data[i]);
}
void bleInit() {
  if (!bleInited) { BLEDevice::init("Honda-OBD-CYD"); bleInited = true; }
}
bool nameMatches(String n) {
  n.toUpperCase();
  for (auto* x : BLE_NAMES) if (n.indexOf(x) >= 0) return true;
  return false;
}
bool knownSvc(BLEAdvertisedDevice& d) {
  return d.haveServiceUUID() &&
         (d.isAdvertisingService(BLEUUID((uint16_t)0xFFF0)) ||
          d.isAdvertisingService(BLEUUID((uint16_t)0xFFE0)) ||
          d.isAdvertisingService(BLEUUID((uint16_t)0x18F0)));
}

// BLE-scan; logt maximaal 'maxLog' apparaten (OBD-achtige eerst) en kiest het eerste OBD-apparaat
int bleScan(int seconds, bool pick, int maxLog, bool& found) {
  bleInit();
  found = false;
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  BLEScanResults* res = scan->start(seconds, false);
#else
  BLEScanResults resObj = scan->start(seconds, false);
  BLEScanResults* res = &resObj;
#endif
  int cnt = res ? res->getCount() : 0, logged = 0;
  for (int pass = 0; pass < 2; pass++) {                       // eerst OBD-achtige, dan overige
    for (int i = 0; i < cnt; i++) {
      BLEAdvertisedDevice d = res->getDevice(i);
      String name = d.getName().c_str();
      String addr = d.getAddress().toString().c_str(); addr.toUpperCase();
      bool obd = nameMatches(name) || knownSvc(d);
      if (pass == 0) Serial.printf("  BLE %s '%s' rssi %d%s\n", addr.c_str(), name.c_str(), d.getRSSI(), obd ? " <- OBD" : "");
      if ((pass == 0) != obd) continue;
      if (obd && !found) {
        found = true;
        if (pick) { if (bleTarget) delete bleTarget; bleTarget = new BLEAdvertisedDevice(d); }
      }
      if (logged < maxLog && (obd || name.length())) {
        LOG("BLE %s %s%s", addr.c_str(), name.c_str(), obd ? " <-" : "");
        logged++;
      }
    }
  }
  scan->clearResults();
  return cnt;
}

bool blePickPair(BLERemoteService* sv, uint16_t rxU, uint16_t txU) {
  BLERemoteCharacteristic* r = sv->getCharacteristic(BLEUUID(rxU));
  BLERemoteCharacteristic* t = sv->getCharacteristic(BLEUUID(txU));
  if (r && t && (r->canNotify() || r->canIndicate()) && (t->canWrite() || t->canWriteNoResponse())) {
    bleRx = r; bleTx = t; return true;
  }
  return false;
}
bool blePickGeneric(BLERemoteService* sv) {
  auto* chars = sv->getCharacteristics();
  if (!chars) return false;
  BLERemoteCharacteristic *r = nullptr, *t = nullptr;
  for (auto& kv : *chars) {
    BLERemoteCharacteristic* c = kv.second;
    if (!r && (c->canNotify() || c->canIndicate())) r = c;
    if (!t && (c->canWrite() || c->canWriteNoResponse())) t = c;
  }
  if (r && t) { bleRx = r; bleTx = t; return true; }
  return false;
}

bool bleConnect() {
  setConn(LG("BLE zoeken...", "Searching BLE..."), C_GREY);
  LOG(LG("BLE: zoeken (5 s)...", "BLE: searching (5 s)..."));
  bool found;
  bleScan(5, true, 2, found);
  if (!found) { LOG(LG("BLE: geen OBD-apparaat gezien", "BLE: no OBD device seen")); return false; }
  setConn(LG("BLE verbinden...", "Connecting BLE..."), C_GREY);
  if (!bleClient) bleClient = BLEDevice::createClient();
  if (!bleClient->connect(bleTarget)) { LOG(LG("BLE: verbinden mislukt", "BLE: connection failed")); return false; }
  bleRx = bleTx = nullptr;
  struct { uint16_t svc, rx, tx; } known[] = {{0xFFF0, 0xFFF1, 0xFFF2}, {0xFFE0, 0xFFE1, 0xFFE1}, {0x18F0, 0x2AF0, 0x2AF1}};
  for (auto& k : known) {
    BLERemoteService* sv = bleClient->getService(BLEUUID(k.svc));
    if (sv && blePickPair(sv, k.rx, k.tx)) break;
    if (sv && blePickGeneric(sv)) break;
  }
  if (!bleRx) {
    auto* svcs = bleClient->getServices();
    if (svcs) for (auto& kv : *svcs) {
      String u = kv.second->getUUID().toString().c_str();
      if (u.indexOf("1800") >= 0 || u.indexOf("1801") >= 0) continue;
      if (blePickGeneric(kv.second)) break;
    }
  }
  if (!bleRx || !bleTx) { LOG(LG("BLE: geen ELM-dienst gevonden", "BLE: no ELM service found")); bleClient->disconnect(); return false; }
  bleTxResp = !bleTx->canWriteNoResponse();
#if BOARD_S3
  { String n = bleTarget->getName().c_str(); if (!n.length()) n = bleTarget->getAddress().toString().c_str();
    LOCK(); strlcpy(linkName, n.c_str(), sizeof(linkName)); UNLOCK(); }
#endif
  bleRx->registerForNotify(bleNotify);
#if BOARD_S3
  bleClient->updateConnParams(8, 12, 0, 400);          // vaker contact (10-15 ms): meer metingen per seconde
#endif
  LOG(LG("CHX verbonden via BLE", "Adapter connected via BLE"));
  return true;
}

// ---------------------------------------------------------------- Wi-Fi-adapters (alleen Hosyond)
// Zoekt zelf naar een open netwerk met een OBD-naam ("WiFi-OBDII", "V-LINK", ...); niets in te stellen.
// BLE en Wi-Fi staan nooit tegelijk aan: samen zou Wi-Fi in de spaarstand moeten, en dat kost tot 100 ms per vraag.
#if BOARD_S3
#define OBD_IP    IPAddress(192, 168, 0, 10)       // meest gebruikte adres; eerst wordt het routeradres geprobeerd
static const char* WIFI_NAMES[] = {"OBD", "ELM327", "V-LINK", "VLINK", "VGATE", "VEEPEAK", "KONNWEI"};
static WiFiClient wobd;
static volatile bool wifiUp = false;               // bijgehouden door de OBD-taak; het scherm leest alleen deze

void bleStop() {
  if (!bleInited) return;
  if (bleClient && bleClient->isConnected()) bleClient->disconnect();
  if (bleTarget) { delete bleTarget; bleTarget = nullptr; }
  bleRx = bleTx = nullptr;
  bleClient = nullptr;                             // deinit ruimt de client zelf op
  BLEDevice::deinit(false);
  bleInited = false;
}
void wifiStop() {
  wifiUp = false;
  wobd.stop();
  if (WiFi.getMode() != WIFI_OFF) { WiFi.disconnect(true); WiFi.mode(WIFI_OFF); }
}
bool wifiNameMatches(String n) {
  n.toUpperCase();
  for (auto* x : WIFI_NAMES) if (n.indexOf(x) >= 0) return true;
  return false;
}
// netwerken zoeken; geeft de naam van de sterkste open OBD-adapter
bool wifiFind(String& ssid, int maxLog) {
  bleStop();
  WiFi.persistent(false);                          // niets in het flashgeheugen
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  int n = WiFi.scanNetworks(false, false, false, 150), best = -1000, logged = 0;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    bool obd = wifiNameMatches(s), open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    if (!obd) continue;
    if (logged++ < maxLog || !open) LOG("Wi-Fi '%s' %d dBm%s", s.c_str(), (int)WiFi.RSSI(i), open ? " <-" : LG(" (wachtwoord nodig)", " (needs a password)"));
    if (open && WiFi.RSSI(i) > best) { best = WiFi.RSSI(i); ssid = s; }
  }
  WiFi.scanDelete();
  return best > -1000;
}
bool wifiConnect() {
  setConn(LG("Wi-Fi zoeken...", "Searching Wi-Fi..."), C_GREY);
  String ssid;
  if (!wifiFind(ssid, 1)) { LOG(LG("Wi-Fi: geen OBD-adapter gezien", "Wi-Fi: no OBD adapter seen")); wifiStop(); return false; }
  setConn(LG("Wi-Fi verbinden...", "Connecting Wi-Fi..."), C_GREY);
  WiFi.begin(ssid.c_str());
  for (int i = 0; i < 100 && WiFi.status() != WL_CONNECTED && !restartReq && !scanReq; i++) vTaskDelay(pdMS_TO_TICKS(100));
  if (WiFi.status() == WL_CONNECTED) {
    IPAddress gw = WiFi.gatewayIP();
    for (uint16_t port : {35000, 23})
      for (int k = 0; k < 2; k++) {
        IPAddress ip = k ? OBD_IP : gw;
        if ((k && ip == gw) || (!k && ip == IPAddress(0, 0, 0, 0)) || restartReq || scanReq) continue;
        if (!wobd.connect(ip, port, 1500)) continue;
        wobd.setNoDelay(true);
        LOCK(); strlcpy(linkName, ssid.c_str(), sizeof(linkName)); UNLOCK();
        LOG(LG("Verbonden via Wi-Fi (%s:%u)", "Connected via Wi-Fi (%s:%u)"), ip.toString().c_str(), (unsigned)port);
        wifiUp = true;
        return true;
      }
  }
  LOG(LG("Wi-Fi: '%s' geeft geen verbinding", "Wi-Fi: '%s' does not connect"), ssid.c_str());
  wifiStop();
  return false;
}
#endif

// ---------------------------------------------------------------- algemeen
bool linkUp() {
#if BOARD_S3
  if (activeLink == 3) return wifiUp;
#else
  if (activeLink == 1) return bt.connected();
#endif
  if (activeLink == 2) return bleClient && bleClient->isConnected() && bleTx;
  return false;
}
void linkDisconnect() {
#if BOARD_S3
  if (activeLink == 3) wifiStop();
#else
  if (activeLink == 1) bt.disconnect();
#endif
  if (activeLink == 2 && bleClient) bleClient->disconnect();
  activeLink = 0;
}
bool linkConnect() {
  activeLink = 0;
#if BOARD_S3
  // automatisch: eerst de soort die de vorige keer werkte, dan de andere
  static uint8_t lastKind = prefs.getUChar("lnk", 2);              // 2 = BLE, 3 = Wi-Fi
  uint8_t first = cfgMode == 1 ? 2 : (cfgMode == 2 ? 3 : deadKind ? 5 - deadKind : lastKind);
  deadKind = 0;
  for (int k = 0; k < (cfgMode ? 1 : 2) && !restartReq && !scanReq; k++) {
    uint8_t kind = k ? 5 - first : first;
    bool ok;
    if (kind == 2) { wifiStop(); ok = bleConnect(); } else ok = wifiConnect();
    if (!ok) continue;
    activeLink = kind;
    if (kind != lastKind) { lastKind = kind; prefs.putUChar("lnk", kind); }
    return true;
  }
#else
  if (cfgMode == 0 && classicConnect()) { activeLink = 1; return true; }
  if (cfgMode == 1 && bleConnect()) { activeLink = 2; return true; }
#endif
  setConn(LG("Adapter niet bereikbaar", "Adapter not reachable"), C_ORANGE);
  return false;
}
void linkWrite(const String& s) {
#if BOARD_S3
  if (activeLink == 3) wobd.write((const uint8_t*)s.c_str(), s.length());
#else
  if (activeLink == 1) bt.print(s);
#endif
  if (activeLink == 2 && bleTx) bleTx->writeValue((uint8_t*)s.c_str(), s.length(), bleTxResp);
}
void linkPump() {
#if BOARD_S3
  if (activeLink == 3) {
    while (wobd.available()) rbPush((char)wobd.read());
    static uint32_t chk = 0;
    if (millis() - chk > 500) { chk = millis(); if (WiFi.status() != WL_CONNECTED || !wobd.connected()) wifiUp = false; }
  }
#else
  if (activeLink == 1) while (bt.available()) rbPush((char)bt.read());
#endif
  // BLE vult de buffer zelf via notify
}

// ---------------------------------------------------------------- scan (knop op de verbindingspagina)
void doScan() {
  linkDisconnect();
  setConn(LG("Scannen...", "Scanning..."), C_GREY);
#if BOARD_S3
  if (cfgMode != 2) {
    bool found;
    wifiStop();
    int cnt = bleScan(6, false, 3, found);
    LOG(LG("BLE: %d app., OBD-dongle %s", "BLE: %d dev., OBD adapter %s"), cnt, found ? LG("GEZIEN", "SEEN") : LG("niet gezien", "not seen"));
  }
  if (cfgMode != 1) {
    String id;
    LOG(LG("Wi-Fi: OBD-adapter %s", "Wi-Fi: OBD adapter %s"), wifiFind(id, 3) ? LG("GEZIEN", "SEEN") : LG("niet gezien", "not seen"));
    wifiStop();
  }
  setConn(LG("Scan klaar", "Scan done"), C_GREY);
  connHoldUntil = millis() + 20000;
#else
  if (cfgMode == 1) {
    bool found;
    int cnt = bleScan(6, false, 3, found);
    LOG(LG("BLE: %d app., OBD-dongle %s", "BLE: %d dev., OBD adapter %s"), cnt, found ? LG("GEZIEN", "SEEN") : LG("niet gezien", "not seen"));
    setConn(LG("Scan klaar", "Scan done"), C_GREY);
    connHoldUntil = millis() + 20000;
    return;
  }
  LOG(LG("Scan klassiek (8 s)...", "Scanning classic (8 s)..."));
  BTScanResults* r = bt.discover(8000);
  int n = r ? r->getCount() : 0, logged = 0;
  bool macSeen = false;
  for (int i = 0; i < n; i++) {
    BTAdvertisedDevice* d = r->getDevice(i);
    String a = d->getAddress().toString().c_str(); a.toUpperCase();
    String nm = d->getName().c_str();
    bool me = (a == macStr(cfgMac));
    if (me) macSeen = true;
    Serial.printf("  BT  %s '%s' rssi %d%s\n", a.c_str(), nm.c_str(), d->getRSSI(), me ? " <- CHX" : "");
    if (logged < 2 && (me || nameMatches(nm))) { LOG("BT  %s %s", a.c_str(), nm.c_str()); logged++; }
  }
  LOG(LG("Klassiek: %d app., CHX-adres %s", "Classic: %d dev., adapter address %s"), n, macSeen ? LG("GEZIEN", "SEEN") : LG("niet gezien", "not seen"));
  setConn(LG("Scan klaar", "Scan done"), C_GREY);
  connHoldUntil = millis() + 20000;          // 20 s tijd om te lezen
#endif
}

// ===========================================================================
//  ELM327
// ===========================================================================
String elmCmd(const char* cmd, uint32_t timeoutMs = 2000) {
  if (!linkUp()) return "";
  static bool late = false;                    // vorige vraag was te laat: eerst dat antwoord afwachten,
  if (late) {                                  // anders schuiven alle volgende antwoorden een vraag op
    uint32_t w = millis(); char c = 0;
    while (c != '>' && millis() - w < 2500 && linkUp()) { linkPump(); if (!rbPop(c)) { c = 0; delay(2); } }
    late = false;
  }
  linkPump();                                  // ook wat nog in de Bluetooth-buffer staat weggooien
  rbClear();
  linkWrite(String(cmd) + "\r");
  String out;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    linkPump();
    char c;
    while (rbPop(c)) {
      if (c == '>') { out.trim(); return out; }
      if (c == '\n') c = '\r';
      if (c) out += c;
    }
    delay(2);
    if (!linkUp()) { out.trim(); return out; }
  }
  late = true;                                 // geen '>' binnen de tijd
  out.trim();
  return out;
}

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

String cleanLine(String l) {
  l.replace(" ", "");
  l.toUpperCase();
  int colon = l.indexOf(':');
  if (colon >= 0 && colon <= 2) l = l.substring(colon + 1);
  return l;
}

bool parseResp(const String& resp, const String& prefix, uint8_t* out, int maxB, int& n) {
  int start = 0;
  while (start < (int)resp.length()) {
    int end = resp.indexOf('\r', start);
    if (end < 0) end = resp.length();
    String line = cleanLine(resp.substring(start, end));
    start = end + 1;
    if (!line.startsWith(prefix)) continue;
    n = 0;
    for (int i = prefix.length(); i + 1 < (int)line.length() && n < maxB; i += 2) {
      int h = hexVal(line[i]), l = hexVal(line[i + 1]);
      if (h < 0 || l < 0) break;
      out[n++] = h * 16 + l;
    }
    return true;
  }
  return false;
}

void readSupported() {
  memset(supported, 0, sizeof(supported));
  supported[PSEUDO_VBAT] = true;
  for (int base = 0x00; base <= 0xA0; base += 0x20) {
    if (base > 0 && !supported[base]) break;
    char cmd[8], pre[8];
    sprintf(cmd, "01%02X", base);
    sprintf(pre, "41%02X", base);
    uint8_t d[4]; int n = 0;
    String r = elmCmd(cmd, base == 0 ? 10000 : 3000);
    if (!parseResp(r, pre, d, 4, n) || n < 4) break;
    for (int i = 0; i < 32; i++)
      if (d[i / 8] & (0x80 >> (i % 8))) supported[base + 1 + i] = true;
  }
}

#define LIST_ROWS 6
void addListPages(const char* title, std::initializer_list<uint16_t> want) {
  std::vector<uint16_t> v;
  for (uint16_t p : want) if (supported[p] && findPid(p)) v.push_back(p);
  int parts = (v.size() + LIST_ROWS - 1) / LIST_ROWS;
  for (int i = 0; i < parts; i++) {
    Page pg; pg.type = P_LIST;
    pg.title = title;
    if (parts > 1) pg.title += " " + String(i + 1);
    for (int j = i * LIST_ROWS; j < (int)v.size() && j < (i + 1) * LIST_ROWS; j++) pg.pids.push_back(v[j]);
    pages.push_back(pg);
  }
}

void buildPages(bool withRest) {
  pages.clear();
  Page dash; dash.type = P_DASH; dash.title = "Dashboard";
  // toerental 2 van de 3 vragen (vloeiende toerenteller), snelheid om de 6, de rest af en toe
  for (uint16_t p : {0x0C, 0x0C, 0x0D, 0x0C, 0x0C, 0x11, 0x0C, 0x0C, 0x0D, 0x0C, 0x0C, 0x04,
                     0x0C, 0x0C, 0x0D, 0x0C, 0x0C, 0x05, 0x0C, 0x0C, 0x0D, 0x0C, 0x0C, 0x11,
                     0x0C, 0x0C, 0x0D, 0x0C, 0x0C, PSEUDO_VBAT, 0x0C, 0x0C, 0x0D, 0x0C, 0x0C, 0x0F,
                     0x0C, 0x0C, 0x0D, 0x0C, 0x0C, 0x01})
    if (supported[p]) dash.pids.push_back(p);
  pages.push_back(dash);

  addListPages(LG("Temperaturen", "Temperatures"), {0x05, 0x0F, 0x5C, 0x46, 0x3C});
  addListPages(LG("Motor", "Engine"),        {0x0C, 0x04, 0x11, 0x0B, 0x0E, 0x10, 0x43, 0x45});
  addListPages(LG("Brandstof", "Fuel"),    {0x06, 0x07, 0x08, 0x09, 0x0A, 0x2F, 0x5E, 0x44});
  addListPages("Lambda",       {0x14, 0x15, 0x16, 0x18});
  addListPages(LG("Elektrisch", "Electrical"),   {PSEUDO_VBAT, 0x42, 0x1F, 0x31, 0x21, 0x4D, 0x4E, 0x30});

  if (withRest) {
    std::vector<uint16_t> shown;
    for (auto& pg : pages) for (auto p : pg.pids) shown.push_back(p);
    std::vector<uint16_t> rest;
    for (int i = 0; i < NUM_PIDS; i++) {
      uint16_t p = PIDS[i].pid;
      if (!supported[p] || p == 0x01) continue;           // MIL-status staat op het dashboard
      bool s = false; for (auto x : shown) if (x == p) s = true;
      if (!s) rest.push_back(p);
    }
    for (size_t i = 0; i < rest.size(); i += LIST_ROWS) {
      Page pg; pg.type = P_LIST; pg.title = LG("Overig", "Other");
      for (size_t j = i; j < rest.size() && j < i + LIST_ROWS; j++) pg.pids.push_back(rest[j]);
      pages.push_back(pg);
    }
  }
  Page mx; mx.type = P_MAX; mx.title = LG("Rit maximaal", "Trip maximum");
  for (uint16_t p : {0x0C, 0x0D, 0x0C, 0x11, 0x0C, 0x05, 0x0C, 0x04}) if (supported[p]) mx.pids.push_back(p);
  pages.push_back(mx);

  Page tr; tr.type = P_TRIP; tr.title = LG("Ritcomputer", "Trip computer");
  pages.push_back(tr);
  Page ac; ac.type = P_ACCEL; ac.title = LG("Sprinttijden", "Sprint times");
  pages.push_back(ac);
  Page dr; dr.type = P_DRAG; dr.title = LG("Sprint afstand", "Drag strip");
  pages.push_back(dr);
  Page dy; dy.type = P_DYNO; dy.title = LG("Virtuele dyno", "Virtual dyno");
  pages.push_back(dy);
  Page bt; bt.type = P_BATT; bt.title = LG("Accu", "Battery");
  pages.push_back(bt);
  Page fu; fu.type = P_FUEL; fu.title = LG("Verbruik", "Fuel use");
  for (uint16_t p : {0x0C, 0x0B, 0x0D, 0x0C, 0x0B, 0x11, 0x0C, 0x0B, 0x0D, 0x0F, 0x10, 0x06})
    if (supported[p]) fu.pids.push_back(p);
  pages.push_back(fu);
  Page lm; lm.type = P_LAMBDA; lm.title = LG("Mengsel & lambda", "Mixture & lambda");
  for (uint16_t p : {0x14, 0x06, 0x14, 0x0C, 0x14, 0x07, 0x14, 0x06, 0x14, 0x05})
    if (supported[p]) lm.pids.push_back(p);
  pages.push_back(lm);
  Page sv; sv.type = P_SERVICE; sv.title = LG("Onderhoud", "Maintenance");
  pages.push_back(sv);
  Page rp; rp.type = P_REPLAY; rp.title = LG("Rit terugkijken", "Trip replay");
  pages.push_back(rp);
  Page dtc; dtc.type = P_DTC; dtc.title = LG("Foutcodes", "Fault codes");
  pages.push_back(dtc);
  Page fz; fz.type = P_FREEZE; fz.title = "Freeze frame";
  pages.push_back(fz);
  Page rd; rd.type = P_READY; rd.title = LG("Zelftests (APK)", "Readiness tests");
  pages.push_back(rd);
  Page cn; cn.type = P_CONN; cn.title = LG("Verbinding", "Connection");
  pages.push_back(cn);
  Page inf; inf.type = P_INFO; inf.title = "Info";
  pages.push_back(inf);
  Page st; st.type = P_SET; st.title = LG("Instellingen", "Settings");
  pages.push_back(st);
  if (pageIdx >= (int)pages.size()) pageIdx = 0;
}

bool elmInit() {
  elmReady = false;
  setConn(LG("ELM327 starten...", "Starting ELM327..."), C_GREY);
  elmCmd("ATZ", 3000);
  delay(300);
  { String v = elmCmd("ATI", 1500); LOCK(); elmVersion = v; UNLOCK(); }
#if BOARD_S3
  if (!elmVersion.length()) {                          // verbonden, maar geen ELM327: loslaten en de andere soort proberen
    LOG(LG("Adapter antwoordt niet", "Adapter does not answer"));
    deadKind = activeLink;
    linkDisconnect();
    return false;
  }
#endif
  elmCmd("ATE0"); elmCmd("ATL0"); elmCmd("ATS0"); elmCmd("ATH0");
  elmCmd("ATAT1");
  LOG("ELM: %s", elmVersion.c_str());

  uint8_t sp = prefs.getUChar("proto", 0);
  String spCmd = sp ? String("ATSPA") + String(sp, HEX) : String("ATSP0");
  spCmd.toUpperCase();
  elmCmd(spCmd.c_str());
  setConn(sp ? LG("ECU verbinden...", "Connecting to ECU...") : LG("Protocol zoeken...", "Searching protocol..."), C_GREY);
  String r = elmCmd("0100", sp ? 8000 : 15000);
  uint8_t d0[4]; int n0;
  bool ok = parseResp(r, "4100", d0, 4, n0) && n0 == 4;
  if (!ok) {
#if BOARD_S3
    // Goedkope adapters vinden de K-lijn van oudere auto's vaak niet met automatisch zoeken. Dan elk protocol apart:
    // 3 = ISO 9141-2, 4/5 = KWP2000, 6-9 = CAN, 1/2 = J1850. Het bekende protocol blijft bewaard (contact kan uit staan).
    static uint8_t miss = 0;
    if (!quietBoot && (!sp || ++miss % 3 == 0)) {
      for (char p : {'0', '3', '5', '4', '6', '8', '7', '9', '1', '2'}) {
        if ((p == '0' && !sp) || p - '0' == sp) continue;
        if (!linkUp() || restartReq || scanReq) break;
        char c[8]; snprintf(c, sizeof(c), "ATSP%c", p);
        setConn(String(LG("Protocol zoeken: ", "Trying protocol: ")) + p, C_GREY);
        elmCmd(c);
        r = elmCmd("0100", 12000);
        if (parseResp(r, "4100", d0, 4, n0) && n0 == 4) { ok = true; miss = 0; break; }
      }
    }
#else
    if (sp) prefs.putUChar("proto", 0);
#endif
  }
  if (!ok) {
    LOG("ECU: %s", r.length() ? r.c_str() : LG("geen antwoord", "no answer"));
    setConn(LG("Geen antwoord ECU (contact aan?)", "No ECU answer (ignition on?)"), C_ORANGE);
    return false;
  }

  String dp = elmCmd("ATDPN");
  dp.trim();
  char pc = dp.length() ? dp[dp.length() - 1] : '0';
  isCan = (pc >= '6' && pc <= '9') || (pc >= 'A' && pc <= 'C');
  int pv = hexVal(pc);
  if (pv > 0 && pv != sp) prefs.putUChar("proto", pv);
  { String v = elmCmd("ATDP"); LOCK(); protoName = v; UNLOCK(); }     // het scherm leest deze ook
  LOG("Protocol: %s", protoName.c_str());

  // Kan de dongle "na 1 antwoord stoppen"? Dan hoeft hij niet op meer ECU's te wachten:
  // per vraag tientallen ms sneller, dus meer metingen per seconde (vloeiender).
  { uint8_t d1[4]; int n1 = 0;
    String r1 = elmCmd("010C1", 1500);
    elmOne = parseResp(r1, "410C", d1, 4, n1) && n1 >= 2;
    LOG(LG("Snel uitlezen (1 antwoord): %s", "Fast reads (1 answer): %s"), elmOne ? LG("ja", "yes") : LG("nee", "no")); }

  setConn(LG("PID's uitlezen...", "Reading PIDs..."), C_GREY);
  readSupported();
  LOCK(); buildPages(true); UNLOCK();
  memset(valTime, 0, sizeof(valTime));
  dtcNeedRead = true;
  elmReady = true;
  setConn(LG("Verbonden", "Connected"), C_GREEN);
  return true;
}

void goOffline() {
  elmReady = false;
  gearShown = 0; gearCand = 0; gearCandN = 0; spdLastT = spdPrevT = 0;
  dtcConfirm = false;
  dtcValid = false; dtcCount = 0; milOn = false; dtcMsg = "";
  for (int i = 0; i < NUM_PIDS; i++) supported[PIDS[i].pid] = true;
  buildPages(false);
  memset(valTime, 0, sizeof(valTime));
}

void readPid(uint16_t pid) {
  const PidDef* p = findPid(pid);
  if (!p) return;
  if (pid == PSEUDO_VBAT) {
    String r = elmCmd("ATRV", 1000);
    float v = r.toFloat();
    if (v > 1) { vals[pid] = v; valTime[pid] = millis(); obdReads = obdReads + 1; battSample(pid, v, valTime[pid]); }
    return;
  }
  char cmd[8], pre[8];
  sprintf(cmd, elmOne ? "01%02X1" : "01%02X", pid);
  sprintf(pre, "41%02X", pid);
  uint8_t d[8]; int n = 0;
  String r = elmCmd(cmd, 1500);
  if (parseResp(r, pre, d, 8, n) && n >= p->bytes) {
    vals[pid] = p->fn(d);
    float rawSpd = vals[pid];                                   // snelheid zoals de ECU hem geeft
    if (pid == 0x0D) vals[pid] = rawSpd * tyreFactor();         // omgerekend naar de eigen banden
    valTime[pid] = millis();
    obdReads = obdReads + 1;
    updateMax(pid, vals[pid]);
    if (pid == 0x01) milOn = ((int)vals[pid]) & 0x80;
    if (pid == 0x0D) { gearSpeedSample(rawSpd, valTime[pid]);   // versnelling: ECU-snelheid
                       accelUpdate(vals[pid], valTime[pid]); accel2Update(vals[pid], valTime[pid]);
                       accel3Update(vals[pid], valTime[pid]); tripUpdate(vals[pid], valTime[pid]);
                       dragSpeed(vals[pid], valTime[pid]); }
    if (pid == 0x0C) { dynoSample(vals[pid], valTime[pid]); dragRpm(vals[pid], valTime[pid]); }
    smoothSample(pid, vals[pid], valTime[pid]);
    battSample(pid, vals[pid], valTime[pid]);
    if (pid == 0x0C) fuelTick(valTime[pid]);
    if (pid == 0x14) o2Sample(vals[pid]);
  }
}

String dtcStr(uint8_t a, uint8_t b) {
  const char t[] = "PCBU";
  char s[8];
  sprintf(s, "%c%X%X%02X", t[a >> 6], (a >> 4) & 3, a & 0xF, b);
  return String(s);
}
void addDtc(uint8_t a, uint8_t b);
int hexByte(const String& s, int i) {                    // -1 = geen geldige hex
  int h = hexVal(s[i]), l = hexVal(s[i + 1]);
  return h < 0 || l < 0 ? -1 : h * 16 + l;
}
bool addDtcHex(const String& s, int i) {
  int a = hexByte(s, i), b = hexByte(s, i + 2);
  if (a < 0 || b < 0) return false;
  addDtc(a, b); return true;
}
void addDtc(uint8_t a, uint8_t b) {
  if ((a == 0 && b == 0) || dtcCount >= 16) return;
  String s = dtcStr(a, b);
  for (int i = 0; i < dtcCount; i++) if (dtcs[i] == s) return;
  dtcs[dtcCount++] = s;
}

void readDTCs() {
  LOCK(); dtcMsg = LG("Lezen...", "Reading..."); UNLOCK();
  String r1 = elmCmd("0101", 2000);
  String r = elmCmd("03", 5000);
  LOCK();
  dtcCount = 0; dtcValid = false; dtcMsg = "";
  uint8_t d[8]; int n;
  if (parseResp(r1, "4101", d, 8, n) && n >= 1) milOn = d[0] & 0x80;
  String up = r; up.replace(" ", ""); up.toUpperCase();
  if (up.indexOf("NODATA") >= 0) { dtcValid = true; }
  else if (isCan && r.indexOf(':') >= 0) {            // CAN multi-frame (K-lijn: "BUS INIT: OK" heeft ook een :)
    String all; int start = 0;
    while (start < (int)r.length()) {
      int end = r.indexOf('\r', start); if (end < 0) end = r.length();
      String l = r.substring(start, end); start = end + 1;
      if (l.indexOf(':') < 0) continue;
      all += cleanLine(l);
    }
    int p = all.indexOf("43");
    if (p >= 0 && p + 3 < (int)all.length()) {
      int i = p + 2;
      int cnt = hexByte(all, i); i += 2;
      for (int k = 0; k < cnt && i + 3 < (int)all.length(); k++, i += 4)
        if (!addDtcHex(all, i)) break;
      dtcValid = true;
    }
  } else {                                            // K-line: "43" + 3 codes per regel
    int start = 0;
    while (start < (int)r.length()) {
      int end = r.indexOf('\r', start); if (end < 0) end = r.length();
      String l = cleanLine(r.substring(start, end)); start = end + 1;
      if (!l.startsWith("43")) continue;
      dtcValid = true;
      int i = 2;
      if (isCan) i += 2;
      for (; i + 3 < (int)l.length(); i += 4)
        if (!addDtcHex(l, i)) break;
    }
  }
  if (!dtcValid) dtcMsg = LG("Geen geldig antwoord", "No valid answer");
  UNLOCK();
}

void clearDTCs() {
  LOCK(); dtcMsg = LG("Wissen...", "Clearing..."); UNLOCK();
  String r = elmCmd("04", 5000);
  String up = r; up.replace(" ", ""); up.toUpperCase();
  String msg = up.indexOf("44") >= 0 ? LG("Gewist", "Cleared") : LG("Wissen mislukt", "Clearing failed");
  delay(800);
  readDTCs();
  LOCK(); dtcMsg = msg; UNLOCK();
}

// ===========================================================================
//  Rit-maxima, schakellamp en schakeladvies
// ===========================================================================
struct RideMax { float spd, rpm, cool, thr; uint32_t start; };
static RideMax rmax = {0, 0, -99, 0, 0};
static float thrIdle = 100;

bool fresh(uint16_t pid, uint32_t ms) { return valTime[pid] && millis() - valTime[pid] < ms; }
float relThrottle() {
  float t = vals[0x11];
  float base = thrIdle < 50 ? thrIdle : 0;
  float r = (t - base) * 100.0f / (100.0f - base);
  return r < 0 ? 0 : (r > 100 ? 100 : r);
}

void resetMax() { rmax = {0, 0, -99, 0, millis()}; }
void updateMax(uint16_t pid, float v) {
  switch (pid) {
    case 0x0D: if (v > rmax.spd)  rmax.spd = v;  break;
    case 0x0C: if (v > rmax.rpm)  rmax.rpm = v;  break;
    case 0x05: if (v > rmax.cool) rmax.cool = v; break;
    case 0x11: if (v < thrIdle) thrIdle = v;
               if (relThrottle() > rmax.thr) rmax.thr = relThrottle(); break;
  }
}

enum Advice { ADV_NONE, ADV_UP, ADV_DOWN };
static volatile Advice advice = ADV_NONE;
volatile bool shiftNow = false;
static Advice   advCand = ADV_NONE;
static uint32_t advSince = 0;

void updateShift() {
  float rpm = fresh(0x0C, 1500) ? vals[0x0C] : 0;
  float spd = fresh(0x0D, 4000) ? vals[0x0D] : -1;
  bool hasThr = fresh(0x11, 4000), hasLoad = fresh(0x04, 4000);
  float thr = hasThr ? relThrottle() : -1;
  float load = hasLoad ? vals[0x04] : -1;
  bool hard = (hasThr && thr >= HARD_THROTTLE) || (hasLoad && load >= HARD_LOAD) || (!hasThr && !hasLoad);
  shiftNow = rpm >= SHIFT_RPM && hard;
#if BOARD_S3
  // precies 1 piepje als de schakellamp aangaat; pas weer na het zakken van de toeren (geen geratel rond de grens)
  static bool beepArmed = true;
  if (setBeep > 0.5f && rpm > SHIFT_RPM - 2000) beepArm();
  if (shiftNow && beepArmed) { beepArmed = false; if (setBeep > 0.5f) beepPlay((int)setBeepHz, (int)setBeepVol); }
  else if (rpm < SHIFT_RPM - 200) beepArmed = true;
#endif

  Advice cand = ADV_NONE;
  if (!shiftNow && hasThr && spd >= ECO_MIN_SPEED && thr >= 2) {
    if (rpm >= ECO_UP_RPM && thr <= ECO_MAX_THR) cand = ADV_UP;
    else if (rpm > 0 && rpm <= ECO_DOWN_RPM && thr >= 15) cand = ADV_DOWN;
  }
  if (cand != advCand) { advCand = cand; advSince = millis(); }
  if (cand == ADV_NONE) advice = ADV_NONE;
  else if (millis() - advSince >= ECO_HOLD_MS) advice = cand;
}

// ===========================================================================
//  Versnellingsindicator
//  Toerental en snelheid komen niet tegelijk binnen (toerental veel vaker). Daarom
//  wordt de snelheid doorgetrokken naar het moment van de laatste toerenmeting,
//  zodat ze bij elkaar passen, ook tijdens hard optrekken. De getoonde versnelling
//  wisselt pas als de nieuwe twee keer achter elkaar klopt; een "-" (koppeling in,
//  schakelen) pas als dat langer dan ~1 s zo blijft.
// ===========================================================================
#define GEAR_HOLD_DASH 1200      // ms zonder passende versnelling voordat "-" verschijnt
#define GEAR_HOLD_STOP 800       // ms stilstaan voordat de aanduiding verdwijnt

void gearSpeedSample(float v, uint32_t t) {            // vanuit readPid (snelheid)
  spdPrevV = spdLastV; spdPrevT = spdLastT;
  spdLastV = v; spdLastT = t;
}

// ruwe versnelling op dit moment (0 = stilstand/stationair, -1 = past bij geen versnelling)
int gearRaw(uint32_t now) {
  gearRatio = 0;
  if (!fresh(0x0C, 1500) || !spdLastT || now - spdLastT > 2500) return 0;
  float rpm = vals[0x0C];
  uint32_t tr = valTime[0x0C];
  float spd = spdLastV;
  if (spdPrevT && spdLastT > spdPrevT && spdLastT - spdPrevT < 2500 && tr > spdLastT) {
    float slope = (spdLastV - spdPrevV) / (float)(spdLastT - spdPrevT);       // km/h per ms
    slope = constrain(slope, -0.03f, 0.03f);                                  // max 30 km/h per s
    spd += slope * fminf((float)(tr - spdLastT), 1500.0f);                    // doortrekken naar nu
  }
  if (spd < 8 || rpm < 900) return 0;
  float r = spd / rpm * 1000.0f;
  gearRatio = r;
  int best = -1; float bestErr = 9;
  for (int g = 0; g < 5; g++) {
    float e = fabsf(r - KMH_PER_1000[g]) / KMH_PER_1000[g];
    if (e < bestErr) { bestErr = e; best = g; }
  }
  return bestErr <= GEAR_TOL ? best + 1 : -1;
}

void gearUpdate() {                                     // vanuit de OBD-taak, na elke meting
  uint32_t now = millis();
  int c = gearRaw(now);
  if (c == gearShown) { gearCandN = 0; return; }
  if (c != gearCand) { gearCand = c; gearCandN = 1; gearCandT = now; return; }
  gearCandN++;
  uint32_t held = now - gearCandT;
  bool ok;
  if (c > 0)       ok = gearCandN >= 2 && held >= 150;   // andere versnelling: 2x achter elkaar
  else if (c == 0) ok = held >= GEAR_HOLD_STOP;          // stilstand
  else             ok = held >= GEAR_HOLD_DASH;          // past nergens bij: koppeling in / schakelen
  if (ok) { gearShown = c; gearCandN = 0; }
}

int currentGear() { return elmReady ? gearShown : 0; }
float currentShiftRpm() {
  int g = currentGear();
  return g > 0 ? setShift[g - 1] : setShiftDef;
}
String gearTxt() { int g = currentGear(); return g > 0 ? String(g) : String("-"); }

// ===========================================================================
//  Koude motor
// ===========================================================================
bool coldWarn() {
  return elmReady && !sweepActive && fresh(0x05, 10000) && vals[0x05] < COLD_TEMP &&
         fresh(0x0C, 1500) && vals[0x0C] > COLD_RPM;
}

// ===========================================================================
//  0-100 km/h
// ===========================================================================
enum AccState { ACC_WAIT, ACC_READY, ACC_RUN, ACC_DONE };
static volatile AccState accState = ACC_WAIT;
static uint32_t accStart = 0, accLastZero = 0, accPrevT = 0;
static float accPrevSpd = 0, accResult = 0, accBest = 0;
static bool accNewBest = false;

void accelUpdate(float spd, uint32_t t) {
  switch (accState) {
    case ACC_WAIT:
    case ACC_DONE:
      if (spd < 1) { accState = ACC_READY; accLastZero = t; }
      break;
    case ACC_READY:
      if (spd < 1) accLastZero = t;
      else { accStart = accLastZero + (t - accLastZero) / 2; accState = ACC_RUN; accNewBest = false; }
      break;
    case ACC_RUN:
      if (spd >= 100) {
        float frac = (spd > accPrevSpd) ? (100 - accPrevSpd) / (spd - accPrevSpd) : 1;
        uint32_t tc = accPrevT + (uint32_t)(frac * (t - accPrevT));
        accResult = (tc - accStart) / 1000.0f;
        accState = ACC_DONE;
        if (accBest <= 0 || accResult < accBest) { accBest = accResult; accNewBest = true; prefs.putFloat("best100", accBest); }
        LOG("0-100: %.2f s", accResult);
      } else if (spd < 1) { accState = ACC_READY; accLastZero = t; }
      else if (t - accStart > 60000) accState = ACC_WAIT;
      break;
  }
  accPrevSpd = spd; accPrevT = t;
}

// ===========================================================================
//  80-120 km/h (inhalen)
// ===========================================================================
enum Acc2State { A2_WAIT, A2_ARMED, A2_RUN, A2_DONE };
static volatile Acc2State acc2State = A2_WAIT;
static uint32_t acc2Start = 0, acc2PrevT = 0;
static float acc2PrevSpd = 0, acc2Result = 0, acc2Best = 0;
static bool acc2NewBest = false;

void accel2Update(float spd, uint32_t t) {
  switch (acc2State) {
    case A2_WAIT:
    case A2_DONE:
      if (spd > 1 && spd < 78) acc2State = A2_ARMED;        // eerst onder de 80 komen
      break;
    case A2_ARMED:
      if (spd >= 80 && acc2PrevSpd < 80 && acc2PrevSpd > 0) {
        float frac = (spd > acc2PrevSpd) ? (80 - acc2PrevSpd) / (spd - acc2PrevSpd) : 0;
        acc2Start = acc2PrevT + (uint32_t)(frac * (t - acc2PrevT));
        acc2State = A2_RUN; acc2NewBest = false;
      }
      break;
    case A2_RUN:
      if (spd >= 120) {
        float frac = (spd > acc2PrevSpd) ? (120 - acc2PrevSpd) / (spd - acc2PrevSpd) : 1;
        uint32_t tc = acc2PrevT + (uint32_t)(frac * (t - acc2PrevT));
        acc2Result = (tc - acc2Start) / 1000.0f;
        acc2State = A2_DONE;
        if (acc2Best <= 0 || acc2Result < acc2Best) { acc2Best = acc2Result; acc2NewBest = true; prefs.putFloat("best80", acc2Best); }
        LOG("80-120: %.2f s", acc2Result);
      } else if (spd < 75 || t - acc2Start > 30000) acc2State = A2_WAIT;   // afgebroken
      break;
  }
  acc2PrevSpd = spd; acc2PrevT = t;
}


// ===========================================================================
//  100-200 km/h
// ===========================================================================
enum Acc3State { A3_WAIT, A3_ARMED, A3_RUN, A3_DONE };
static volatile Acc3State acc3State = A3_WAIT;
static uint32_t acc3Start = 0, acc3PrevT = 0;
static float acc3PrevSpd = 0, acc3Result = 0, acc3Best = 0;
static bool acc3NewBest = false;

void accel3Update(float spd, uint32_t t) {
  switch (acc3State) {
    case A3_WAIT:
    case A3_DONE:
      if (spd > 1 && spd < 97) acc3State = A3_ARMED;        // eerst onder de 100 komen
      break;
    case A3_ARMED:
      if (spd >= 100 && acc3PrevSpd < 100 && acc3PrevSpd > 0) {
        float frac = (spd > acc3PrevSpd) ? (100 - acc3PrevSpd) / (spd - acc3PrevSpd) : 0;
        acc3Start = acc3PrevT + (uint32_t)(frac * (t - acc3PrevT));
        acc3State = A3_RUN; acc3NewBest = false;
      }
      break;
    case A3_RUN:
      if (spd >= 200) {
        float frac = (spd > acc3PrevSpd) ? (200 - acc3PrevSpd) / (spd - acc3PrevSpd) : 1;
        uint32_t tc = acc3PrevT + (uint32_t)(frac * (t - acc3PrevT));
        acc3Result = (tc - acc3Start) / 1000.0f;
        acc3State = A3_DONE;
        if (acc3Best <= 0 || acc3Result < acc3Best) { acc3Best = acc3Result; acc3NewBest = true; prefs.putFloat("best200", acc3Best); }
        LOG("100-200: %.2f s", acc3Result);
      } else if (spd < 95 || t - acc3Start > 90000) acc3State = A3_WAIT;   // afgebroken
      break;
  }
  acc3PrevSpd = spd; acc3PrevT = t;
}

// ===========================================================================
//  Sprint over afstand: 60 ft (18,3 m), 1/8 mijl (201 m) en 1/4 mijl (402 m)
//  De afgelegde weg wordt opgeteld uit de snelheid (trapeziumregel). Is de
//  versnelling bekend, dan wordt ook het toerental gebruikt (dat komt veel vaker
//  binnen dan de snelheid): snelheid = toeren x km/h-per-1000 x bandencorrectie.
//  Over K-line blijft het een schatting: 60 ft is het minst nauwkeurig.
// ===========================================================================
enum DragState { DR_WAIT, DR_READY, DR_RUN, DR_DONE };
static const float DR_DIST[3] = {18.288f, 201.168f, 402.336f};
static volatile DragState drState = DR_WAIT;
static uint32_t drStart = 0, drLastT = 0, drLastZero = 0;
static float drDist = 0, drLastV = 0;
static float drT[3] = {0, 0, 0}, drV[3] = {0, 0, 0};       // tijd (s) en eindsnelheid (km/h)
static float drBest[3] = {0, 0, 0};
static bool  drNewBest[3] = {false, false, false};
static const char* DR_KEY[3] = {"bd60", "bd201", "bd402"};

void dragSample(float v, uint32_t t, bool fromSpeed) {
  switch (drState) {
    case DR_WAIT:
    case DR_DONE:
      if (fromSpeed && v < 1) { drState = DR_READY; drLastZero = t; }
      return;
    case DR_READY:
      if (!fromSpeed) return;
      if (v < 1) { drLastZero = t; return; }
      drStart = drLastZero + (t - drLastZero) / 2;          // vertrokken tussen de twee metingen in
      drDist = v / 3.6f * 0.5f * (t - drStart) / 1000.0f;    // tot nu: gelijkmatig optrekken
      drLastT = t; drLastV = v;
      for (int i = 0; i < 3; i++) { drT[i] = 0; drV[i] = 0; drNewBest[i] = false; }
      drState = DR_RUN;
      return;
    case DR_RUN: {
      if (t <= drLastT) return;
      if (fromSpeed && v < 1) { drState = DR_READY; drLastZero = t; return; }   // gestopt: opnieuw
      if (t - drStart > 60000) { drState = DR_WAIT; return; }
      float dt = (t - drLastT) / 1000.0f;
      float d0 = drDist;
      drDist += (drLastV + v) * 0.5f / 3.6f * dt;
      for (int i = 0; i < 3; i++) {
        if (drT[i] > 0 || drDist < DR_DIST[i]) continue;
        float f = (DR_DIST[i] - d0) / fmaxf(drDist - d0, 0.001f);
        drT[i] = (drLastT + f * (t - drLastT) - drStart) / 1000.0f;
        drV[i] = drLastV + f * (v - drLastV);
        if (drBest[i] <= 0 || drT[i] < drBest[i]) { drBest[i] = drT[i]; drNewBest[i] = true; prefs.putFloat(DR_KEY[i], drBest[i]); }
        LOG(LG("Sprint %s: %.2f s bij %.0f km/h", "Drag %s: %.2f s at %.0f km/h"), i == 0 ? "60 ft" : (i == 1 ? "201 m" : "402 m"), drT[i], drV[i]);
      }
      drLastT = t; drLastV = v;
      if (drT[2] > 0) drState = DR_DONE;
      return;
    }
  }
}
// vanuit readPid: snelheid (al gecorrigeerd voor de banden) en toerental
void dragSpeed(float v, uint32_t t) { dragSample(v, t, true); }
void dragRpm(float rpm, uint32_t t) {
  if (drState != DR_RUN) return;
  int g = gearShown;
  if (g < 1 || g > 5 || !fresh(0x0D, 1500)) return;
  float v = rpm * KMH_PER_1000[g - 1] / 1000.0f * tyreFactor();
  float vs = vals[0x0D];
  if (vs < 8 || fabsf(v - vs) > 0.2f * vs + 3) return;    // past niet (koppeling, schakelen): niet gebruiken
  dragSample(v, t, false);
}
void dragResetBest() {
  for (int i = 0; i < 3; i++) { drBest[i] = 0; drNewBest[i] = false; prefs.remove(DR_KEY[i]); }
  drState = DR_WAIT;
}

// ===========================================================================
//  Virtuele dyno
//  Bij vol gas in een vaste versnelling volgt uit hoe snel het toerental oploopt
//  hoeveel kracht er nodig is (massa x versnelling + rol- en luchtweerstand).
//  Kracht x snelheid = vermogen aan de wielen. De snelheid wordt uit het toerental
//  en de versnellingsverhouding berekend: veel fijner dan de km/h van de ECU.
//  Over K-line komen maar ~5-8 metingen per seconde binnen, dus het is een
//  schatting: goed om voor/na te vergelijken, geen echte rollenbank.
// ===========================================================================
#define DY_MAXS  400
#define DY_BIN0  1000.0f
#define DY_BINW  250.0f
#define DY_NB    29                      // 1000 .. 8000 tpm
static float    dyRpmS[DY_MAXS];
static uint32_t dyTS[DY_MAXS];
static volatile int dyN = 0;
static volatile int dyState = 0;         // 0 = wachten, 1 = meten, 2 = klaar, 3 = mislukt
static int      dyGear = 0;
static float    dyMaxRpmRun = 0;
static uint32_t dyStartT = 0;
static float    dyKw[DY_NB], dyNm[DY_NB];          // 0 = geen meting in dit vak
static uint16_t dyRef[DY_NB];                      // referentie: kW x 10
static bool     dyHasRef = false;
static float    dyPeakKw = 0, dyPeakKwRpm = 0, dyPeakNm = 0, dyPeakNmRpm = 0;
static const char* dyMsg = "";
static const float DY_INERT[5] = {1.30f, 1.13f, 1.08f, 1.05f, 1.04f};   // draaiende delen per versnelling

void dynoLoad() { dyHasRef = prefs.getBytes("dyref", dyRef, sizeof(dyRef)) == sizeof(dyRef); }
void dynoSaveRef() {
  for (int i = 0; i < DY_NB; i++) dyRef[i] = (uint16_t)(dyKw[i] * 10 + 0.5f);
  prefs.putBytes("dyref", dyRef, sizeof(dyRef));
  dyHasRef = true;
  LOG(LG("Dyno: referentie bewaard", "Dyno: reference saved"));
}

void dynoSample(float rpm, uint32_t t) {           // vanuit readPid (toerental)
  if (dyState != 1 || dyN >= DY_MAXS) return;
  dyRpmS[dyN] = rpm; dyTS[dyN] = t; dyN = dyN + 1;
}

void dynoCompute(const char* why) {
  int n = dyN, last = 0;
  for (int i = 0; i < n; i++) if (dyRpmS[i] >= dyRpmS[last]) last = i;   // tot het hoogste toerental
  n = last + 1;
  if (n < 8 || dyRpmS[n - 1] - dyRpmS[0] < 1500) {
    dyState = 3; dyMsg = LG("Te kort: trek minstens 1500 tpm door", "Too short: pull at least 1500 rpm");
    return;
  }
  const float k = KMH_PER_1000[dyGear - 1] * tyreFactor() / 1000.0f / 3.6f;   // m/s per tpm, eigen banden
  const float m = setDynoKg, inert = DY_INERT[constrain(dyGear - 1, 0, 4)];
  float sKw[DY_NB] = {0}, sNm[DY_NB] = {0}; int cnt[DY_NB] = {0};
  for (int i = 0; i < n; i++) {
    int a = max(0, i - 2), b = min(n - 1, i + 2);              // helling over 5 metingen
    if (b - a < 2) continue;
    double st = 0, sv = 0, stt = 0, stv = 0; int c = 0;
    for (int j = a; j <= b; j++) {
      double tt = (dyTS[j] - dyTS[a]) / 1000.0, v = dyRpmS[j] * k;
      st += tt; sv += v; stt += tt * tt; stv += tt * v; c++;
    }
    double den = c * stt - st * st;
    if (den < 1e-6) continue;
    float acc = (float)((c * stv - st * sv) / den);           // m/s2
    float v = dyRpmS[i] * k;
    float force = m * inert * acc + m * 9.81f * setCrr + 0.5f * 1.20f * setCdA * v * v;
    float kw = force * v / 1000.0f;
    if (kw <= 0) continue;
    float nm = kw * 1000.0f / (dyRpmS[i] * 2 * PI / 60);      // koppel aan de krukas (zonder verlies)
    int bi = (int)((dyRpmS[i] - DY_BIN0) / DY_BINW + 0.5f);
    if (bi < 0 || bi >= DY_NB) continue;
    sKw[bi] += kw; sNm[bi] += nm; cnt[bi]++;
  }
  float rk[DY_NB], rn[DY_NB];
  for (int i = 0; i < DY_NB; i++) { rk[i] = cnt[i] ? sKw[i] / cnt[i] : 0; rn[i] = cnt[i] ? sNm[i] / cnt[i] : 0; }
  LOCK();
  dyPeakKw = dyPeakNm = 0;
  for (int i = 0; i < DY_NB; i++) {                         // licht gladstrijken (1-2-1)
    if (!cnt[i]) { dyKw[i] = dyNm[i] = 0; continue; }
    float wk = 2 * rk[i], wn = 2 * rn[i], w = 2;
    if (i > 0 && cnt[i - 1])         { wk += rk[i - 1]; wn += rn[i - 1]; w += 1; }
    if (i < DY_NB - 1 && cnt[i + 1]) { wk += rk[i + 1]; wn += rn[i + 1]; w += 1; }
    dyKw[i] = wk / w; dyNm[i] = wn / w;
    float rpm = DY_BIN0 + i * DY_BINW;
    if (dyKw[i] > dyPeakKw) { dyPeakKw = dyKw[i]; dyPeakKwRpm = rpm; }
    if (dyNm[i] > dyPeakNm) { dyPeakNm = dyNm[i]; dyPeakNmRpm = rpm; }
  }
  dyState = 2; dyMsg = why;
  UNLOCK();
  LOG(LG("Dyno %de: %.0f pk %d, %.0f Nm %d (wiel)", "Dyno gear %d: %.0f PS %d, %.0f Nm %d (wheel)"), dyGear, dyPeakKw * 1.36f, (int)dyPeakKwRpm,
      dyPeakNm, (int)dyPeakNmRpm);
}

void dynoTick(bool onPage) {                     // vanuit de OBD-taak, na elke meting
  if (!onPage) {
    if (dyState == 1) { dyState = 3; dyMsg = LG("Afgebroken: pagina verlaten", "Aborted: page left"); }
    return;
  }
  float rpm = fresh(0x0C, 1500) ? vals[0x0C] : 0;
  bool thrOk = fresh(0x11, 2500);
  float thr = thrOk ? relThrottle() : 0;
  if (dyState != 1) {
    int g = currentGear();
    if (g > 0 && thr >= 85 && rpm >= 1500 && rpm < 4200) {
      dyGear = g; dyN = 0; dyMaxRpmRun = rpm; dyStartT = millis(); dyMsg = ""; dyState = 1;
      LOG(LG("Dyno: start in de %de bij %d tpm", "Dyno: start in gear %d at %d rpm"), g, (int)rpm);
    }
    return;
  }
  if (rpm > dyMaxRpmRun) dyMaxRpmRun = rpm;
  if (thrOk && thr < 60)                 dynoCompute(LG("gas los", "throttle lifted"));
  else if (rpm > 0 && rpm < dyMaxRpmRun - 400) dynoCompute(LG("geschakeld", "gear changed"));
  else if (rpm >= RPM_MAX - 100)        dynoCompute(LG("max. toeren", "max. rpm"));
  else if (millis() - dyStartT > 30000 || dyN >= DY_MAXS) dynoCompute(LG("te lang", "too long"));
}

// ===========================================================================
//  Ritcomputer: afstand en tijden, berekend uit de snelheid
// ===========================================================================
static double   tripKm = 0;
static float    totKm = 0, totKmUnsaved = 0;
static double   tripFuelL = 0;                   // liters deze rit (geschat)
static uint32_t tripStart = 0, tripMoveMs = 0, tripIdleMs = 0, tripLastT = 0;
static float    tripLastSpd = 0;

void tripReset() { tripFuelL = 0; tripKm = 0; tripMoveMs = tripIdleMs = 0; tripLastT = 0; tripStart = millis(); }

void tripUpdate(float spd, uint32_t t) {
  if (tripLastT && t > tripLastT && t - tripLastT < 5000) {
    uint32_t dt = t - tripLastT;
    float avg = (spd + tripLastSpd) / 2;                     // trapeziumregel
    double km = avg * dt / 3600000.0;
    tripKm += km;
    totKmUnsaved += km;
    if (avg > 2) tripMoveMs += dt; else tripIdleMs += dt;
    if (totKmUnsaved >= 0.5f) {                               // elke 500 m opslaan
      totKm += totKmUnsaved; totKmUnsaved = 0;
      prefs.putFloat("totkm", totKm);
    }
  }
  tripLastT = t; tripLastSpd = spd;
}

// ===========================================================================
//  Instellingen (pagina "Instellingen")
// ===========================================================================
struct Setting {
  uint8_t group; const char* name; float* v;
  float mn, mx, step; uint8_t dec; const char* unit; const char* key;
};
static const char* SET_GROUPS[] = {"Schakelpunten", "Waarschuwing", "Scherm", "Versnellingen", "Motor en tank", "Onderhoud", "Sweep & dyno", "Banden", "Slapen",
#if BOARD_S3
                                   "Geluid",
#endif
                                   "Language / Taal"};
#define SET_NGROUPS (int)(sizeof(SET_GROUPS) / sizeof(SET_GROUPS[0]))
static Setting SETTINGS[] = {
  {0, "1e versnelling",   &setShift[0], 3000, 8000, 100, 0, "rpm", "sh1"},
  {0, "2e versnelling",   &setShift[1], 3000, 8000, 100, 0, "rpm", "sh2"},
  {0, "3e versnelling",   &setShift[2], 3000, 8000, 100, 0, "rpm", "sh3"},
  {0, "4e versnelling",   &setShift[3], 3000, 8000, 100, 0, "rpm", "sh4"},
  {0, "5e versnelling",   &setShift[4], 3000, 8000, 100, 0, "rpm", "sh5"},
  {0, "Zonder versn.",  &setShiftDef, 3000, 8000, 100, 0, "rpm", "shd"},
  {1, "Rode zone vanaf",  &setRedZone,  4000, 8000, 100, 0, "rpm", "red"},
  {1, "Koud onder",       &setColdTemp,   30,   90,   5, 0, "*C",  "ctp"},
  {1, "Koud: max rpm", &setColdRpm,  2000, 6000, 250, 0, "rpm", "crp"},
  {1, "Te heet vanaf",    &setHotTemp,    90,  125,   1, 0, "*C",  "hot"},
  {1, "Accu laag",        &setBattLow,  11.5f, 13.5f, 0.1f, 1, "V", "bal"},
  {1, "Accu hoog",        &setBattHigh, 14.0f, 16.0f, 0.1f, 1, "V", "bah"},
  {2, "Helderheid dag",   &setBlMax,      40,  255,   5, 0, "",    "bmx"},
#if !BOARD_S3                                                // de Hosyond heeft geen lichtsensor
  {2, "Helderheid nacht", &setBlMin,       5,  200,   5, 0, "",    "bmn"},
  {2, "Auto dimmen",      &setDimAuto,     0,    1,   1, 0, "",    "dim"},
  {2, "Licht: dag",       &setLdrBright,   0, 4095,  10, 0, "",    "ldb"},
  {2, "Licht: nacht",     &setLdrDark,     0, 4095,  10, 0, "",    "ldd"},
#endif
  {2, "Schermbeveil.",    &setSaverMin,    1,   60,   1, 0, "min", "svr"},
  {3, "1e versnelling",   &KMH_PER_1000[0], 2, 60, 0.1f, 1, "",    "g1"},
  {3, "2e versnelling",   &KMH_PER_1000[1], 2, 60, 0.1f, 1, "",    "g2"},
  {3, "3e versnelling",   &KMH_PER_1000[2], 2, 60, 0.1f, 1, "",    "g3"},
  {3, "4e versnelling",   &KMH_PER_1000[3], 2, 60, 0.1f, 1, "",    "g4"},
  {3, "5e versnelling",   &KMH_PER_1000[4], 2, 60, 0.1f, 1, "",    "g5"},
  {4, "Cilinderinhoud",   &setDisp,      0.8f, 3.0f, 0.01f, 2, "l",  "dsp"},
  {4, "Vulgraad",         &setVE,          40,  130, 0.5f, 1, "%",    "ve"},
  {4, "Benzineprijs",     &setFuelPrice, 0.5f, 4.0f, 0.01f, 2, "euro", "fpr"},
  {4, "Tankgrootte",      &setTankL,       20,   80,    1, 0, "l",   "tnk"},
  {5, "Olie + filter",    &setSvcOil,    2000, 50000,  500, 0, "km", "iv0"},
  {5, "Luchtfilter",      &setSvcAir,    5000, 100000, 1000, 0, "km", "iv1"},
  {5, "Bougies",          &setSvcPlug,   5000, 150000, 1000, 0, "km", "iv2"},
  {5, "Distributieriem",  &setSvcBelt,  20000, 200000, 5000, 0, "km", "iv3"},
  {6, "Gauge sweep",      &setSweep,       0,    1,    1, 0, "",    "gsw"},
  {6, "Gewicht + bestuur.", &setDynoKg,  600, 2000,   10, 0, "kg",  "dkg"},
  {6, "Luchtweerst. CdA", &setCdA,      0.3f, 1.2f, 0.01f, 2, "m2", "cda"},
  {6, "Rolweerstand",     &setCrr,    0.005f, 0.03f, 0.001f, 3, "",  "crr"},
  {6, "Aandrijfverlies",  &setLoss,        5,   25,    1, 0, "%",   "dls"},
  {7, "Band breedte",     &setTyW,       135,  255,    5, 0, "mm",  "tyw"},
  {7, "Band hoogte",      &setTyH,        30,   80,    5, 0, "%",   "tyh"},
  {7, "Velgmaat",         &setTyR,        12,   18,    1, 0, "inch", "tyr"},
  {7, "Fabriek breedte",  &setStW,       135,  255,    5, 0, "mm",  "stw"},
  {7, "Fabriek hoogte",   &setStH,        30,   80,    5, 0, "%",   "sth"},
  {7, "Fabriek velg",     &setStR,        12,   18,    1, 0, "inch", "str"},
  {8, "Slapen na",        &setSleepMin,    0,  120,    1, 0, "min", "slp"},
  {8, "Wekcontrole elke", &setWakeSec,     0,  600,   15, 0, "s",   "wks"},
  {BOARD_S3 ? 10 : 9, "Taal",             &setLang,        0,    1,    1, 0, "",    "lang"},
#if BOARD_S3
  {9, "Schakelpiep",      &setBeep,        0,    1,    1, 0, "",    "bep"},
  {9, "Volume",           &setBeepVol,     1,   10,    1, 0, "",    "bpv"},
  {9, "Toonhoogte",       &setBeepHz,   1000, 4000,  100, 0, "Hz",  "bph"},
#endif
  {8, "Motor draait vanaf", &setWakeV,  12.6f, 14.0f, 0.1f, 1, "V",  "wkv"},
};
#define SET_N (int)(sizeof(SETTINGS) / sizeof(SETTINGS[0]))
static float setDefaults[SET_N];
static int groupPos(int g) {                                  // plaats in de rij: taal, (geluid,) schakellamp, ...
  const int first = BOARD_S3 ? 2 : 1;                          // zoveel groepen achteraan de lijst komen vooraan
  return g >= SET_NGROUPS - first ? SET_NGROUPS - 1 - g : g + first;
}
static int nextGroup(int g) {
  int p = (groupPos(g) + 1) % SET_NGROUPS;
  for (int i = 0; i < SET_NGROUPS; i++) if (groupPos(i) == p) return i;
  return 0;
}
static int setGroup = -1;                                     // -1 = het menu met alle groepen

void settingsLoad() {
  for (int i = 0; i < SET_N; i++) {
    setDefaults[i] = *SETTINGS[i].v;                         // beginwaarde onthouden
    *SETTINGS[i].v = prefs.getFloat(SETTINGS[i].key, *SETTINGS[i].v);
  }
}
void settingSet(int i, float v) {
  Setting& st = SETTINGS[i];
  if (st.v == &setLang) {                                    // elke knop wisselt; daarna opnieuw starten
    setLang = setLang > 0.5f ? 0 : 1;
    prefs.putFloat(st.key, setLang);
    restartReq = true;
    return;
  }
  v = roundf(v / st.step) * st.step;                         // netjes op de stap afronden
  v = constrain(v, st.mn, st.mx);
  *st.v = v;
  prefs.putFloat(st.key, v);
#if BOARD_S3
  if (st.group == 9 && setBeep > 0.5f) beepPlay((int)setBeepHz, (int)setBeepVol);   // meteen laten horen
#endif
}
void settingsDefaults() {
  for (int i = 0; i < SET_N; i++) { if (SETTINGS[i].v == &setLang) continue; *SETTINGS[i].v = setDefaults[i]; prefs.remove(SETTINGS[i].key); }
  LOG(LG("Instellingen terug naar standaard", "Settings back to defaults"));
}
// de instellingen van de huidige groep (index in SETTINGS), maximaal 6
int groupItems(int* idx) {
  int n = 0;
  for (int i = 0; i < SET_N && n < 6; i++) if (SETTINGS[i].group == setGroup) idx[n++] = i;
  return n;
}

// ===========================================================================
//  Brandstofverbruik (geschat)
//  De EJ9 heeft geen luchtmassameter. De luchthoeveelheid wordt berekend uit
//  inlaatdruk (MAP), inlaatluchttemperatuur en toerental ("speed density"),
//  met de vulgraad als correctiefactor. Na een volle tank stel je die bij.
// ===========================================================================
static float    fuelLph = 0;                     // verbruik nu (liter per uur)
static double   tankFuelL = 0;                   // liters sinds tanken
static float    tankKm0 = 0, tankSaved = 0;      // km-stand bij het tanken
static uint32_t fuelLastT = 0;
static float    fuelEntry = -1;                  // ingevoerde getankte liters (-1 = berekende waarde)
float kmNow() { return totKm + totKmUnsaved; }
void fuelLoad() {
  tankFuelL = prefs.getFloat("tnkL", 0); tankSaved = tankFuelL;
  tankKm0 = prefs.getFloat("tnk0", -1);
  if (tankKm0 < 0) { tankKm0 = kmNow(); prefs.putFloat("tnk0", tankKm0); }
}
float fuelRateLph() {
  if (!fresh(0x0C, 3000)) return 0;
  float rpm = vals[0x0C];
  if (rpm < 300) return 0;
  float gs;                                      // lucht in gram per seconde
  if (supported[0x10] && fresh(0x10, 5000)) gs = vals[0x10] * setVE / 80.0f;
  else {
    if (!fresh(0x0B, 6000)) return -1;           // nog geen inlaatdruk
    float tk = (fresh(0x0F, 120000) ? vals[0x0F] : 25) + 273.15f;
    gs = vals[0x0B] * setDisp * rpm * (setVE / 100.0f) / (287.05f * tk * 120.0f) * 1000.0f;
  }
  // uitrollen met gas dicht boven ~1400 tpm: de ECU sluit de injectoren af
  if (fresh(0x11, 3000) && relThrottle() < 2 && rpm > 1400 && fresh(0x0D, 3000) && vals[0x0D] > 15) return 0;
  float corr = 1;                                // brandstofcorrecties van de ECU meenemen
  if (fresh(0x06, 15000)) corr += vals[0x06] / 100;
  if (fresh(0x07, 60000)) corr += vals[0x07] / 100;
  corr = constrain(corr, 0.7f, 1.3f);
  return gs / 14.7f * corr * 3600.0f / 745.0f;   // 14,7:1 lucht/benzine, 745 g per liter
}
void fuelTick(uint32_t t) {
  float lph = fuelRateLph();
  if (lph >= 0) {
    fuelLph = lph;
    if (fuelLastT) {
      float dt = (t - fuelLastT) / 1000.0f;
      if (dt > 0 && dt < 3) { double l = lph * dt / 3600.0; tripFuelL += l; tankFuelL += l; }
    }
    fuelLastT = t;
  }
  if (tankFuelL - tankSaved > 0.2) { prefs.putFloat("tnkL", tankFuelL); tankSaved = tankFuelL; }
}
void fuelNewTank() {
  tankFuelL = 0; tankSaved = 0; tankKm0 = kmNow(); fuelEntry = -1;
  prefs.putFloat("tnkL", 0); prefs.putFloat("tnk0", tankKm0);
}
// getankte liters ingevoerd: vulgraad zo aanpassen dat de berekening klopt
void fuelCalibrate() {
  if (fuelEntry > 0.5f && tankFuelL > 1.0) {
    for (int i = 0; i < SET_N; i++)
      if (SETTINGS[i].v == &setVE) settingSet(i, setVE * fuelEntry / (float)tankFuelL);
    LOG(LG("Verbruik bijgesteld: vulgraad %.1f %%", "Fuel use calibrated: VE %.1f %%"), setVE);
  }
  fuelNewTank();
}
float fuelAvgTank() {                            // l/100 km sinds tanken (0 = nog onbekend)
  float km = kmNow() - tankKm0;
  return km > 10 ? tankFuelL / km * 100 : 0;
}

// ===========================================================================
//  Lambdasonde: spanningsverloop en hoe vaak hij wisselt tussen rijk en arm
// ===========================================================================
#define O2_N 120
static uint8_t  o2Buf[O2_N];                     // spanning x 200
static int      o2Head = 0, o2Cnt = 0;
static uint32_t o2SwT[32];
static int      o2SwHead = 0;
static bool     o2Rich = false;
void o2Sample(float v) {
  o2Buf[o2Head] = (uint8_t)constrain((int)(v * 200), 0, 255);
  o2Head = (o2Head + 1) % O2_N;
  if (o2Cnt < O2_N) o2Cnt++;
  bool rich = o2Rich;
  if (v > 0.55f) rich = true; else if (v < 0.35f) rich = false;
  if (rich != o2Rich && o2Cnt > 1) { o2SwT[o2SwHead] = millis(); o2SwHead = (o2SwHead + 1) % 32; }
  o2Rich = rich;
}
int o2Switches10s() {
  int n = 0; uint32_t now = millis();
  for (int i = 0; i < 32; i++) if (o2SwT[i] && now - o2SwT[i] < 10000) n++;
  return n;
}

// ===========================================================================
//  Zelftests (readiness monitors, mode 01 PID 01)
// ===========================================================================
static uint8_t  rdy[4];
static bool     rdyValid = false;
static uint32_t rdyT = 0;
void readReadiness() {
  String r = elmCmd("0101", 2000);
  uint8_t d[8]; int n = 0;
  LOCK();
  if (parseResp(r, "4101", d, 8, n) && n >= 4) { memcpy(rdy, d, 4); rdyValid = true; milOn = d[0] & 0x80; }
  UNLOCK();
  rdyT = millis();
}

// ===========================================================================
//  Freeze frame (mode 02): de omstandigheden toen de foutcode ontstond
// ===========================================================================
static const uint8_t FRZ_PIDS[] = {0x0C, 0x0D, 0x05, 0x04, 0x0B, 0x11, 0x06, 0x07, 0x0F, 0x0E};
#define FRZ_N (int)sizeof(FRZ_PIDS)
static float    frzVal[FRZ_N];
static bool     frzHave[FRZ_N];
static char     frzDtc[8] = "";
static volatile int  frzState = 0;               // 0 = nog lezen, 1 = bezig, 2 = klaar, 3 = geen
static volatile bool frzNeedRead = false;
void readFreeze() {
  frzState = 1;
  uint8_t d[8]; int n = 0;
  String r = elmCmd("020200", 3000);
  if (!parseResp(r, "420200", d, 8, n) || n < 2 || (d[0] == 0 && d[1] == 0)) { frzState = 3; return; }
  String code = dtcStr(d[0], d[1]);
  for (int i = 0; i < FRZ_N; i++) {
    char cmd[8], pre[8];
    sprintf(cmd, "02%02X00", FRZ_PIDS[i]); sprintf(pre, "42%02X00", FRZ_PIDS[i]);
    const PidDef* p = findPid(FRZ_PIDS[i]);
    r = elmCmd(cmd, 2000);
    frzHave[i] = p && parseResp(r, pre, d, 8, n) && n >= p->bytes;
    if (frzHave[i]) frzVal[i] = p->fn(d);
  }
  snprintf(frzDtc, sizeof(frzDtc), "%s", code.c_str());
  frzState = 2;
}

// ===========================================================================
//  Onderhoud: op basis van de door dit scherm gemeten kilometers
// ===========================================================================
struct SvcItem { const char* name; float* interval; const char* key; };
static const SvcItem SVC[4] = {
  {"Olie + filter",   &setSvcOil,  "sv0"},
  {"Luchtfilter",     &setSvcAir,  "sv1"},
  {"Bougies",         &setSvcPlug, "sv2"},
  {"Distributieriem", &setSvcBelt, "sv3"},
};
static float    svcDone[4];                      // km-stand bij de laatste beurt
static int      svcSel = 0;
static uint32_t svcConfirmUntil = 0;
static char     svcToast[48];
void svcLoad() {
  for (int i = 0; i < 4; i++) {
    svcDone[i] = prefs.getFloat(SVC[i].key, -1e9f);
    if (svcDone[i] < -1e8f) { svcDone[i] = kmNow(); prefs.putFloat(SVC[i].key, svcDone[i]); }
  }
}
float svcLeft(int i) { return *SVC[i].interval - (kmNow() - svcDone[i]); }
void svcSet(int i, float done) { svcDone[i] = done; prefs.putFloat(SVC[i].key, done); }
// bij het opstarten: melding als iets binnen 500 km moet gebeuren
bool svcBootWarning() {
  int worst = -1; float wl = 1e9f;
  for (int i = 0; i < 4; i++) if (svcLeft(i) < wl) { wl = svcLeft(i); worst = i; }
  if (worst < 0 || wl > 500) return false;
  const char* nm[4] = {"Olie", "Luchtfilter", "Bougies", "Distr.riem"};
  if (wl < 0) snprintf(svcToast, sizeof(svcToast), LG("%s: %d km te laat", "%s: %d km overdue"), tr(nm[worst]), (int)-wl);
  else        snprintf(svcToast, sizeof(svcToast), LG("%s: nog %d km", "%s: %d km left"), tr(nm[worst]), (int)wl);
  return true;
}

// ===========================================================================
//  Accutest bij het starten
//  Motor uit: de CHX meet heel vaak de accuspanning (ATRV). Zodra de motor
//  aanslaat, kijken we wat de laagste spanning was tijdens het starten.
//  Een gezonde accu zakt bij het starten niet onder ~10 V.
// ===========================================================================
#define CRANK_BUF 96
static float    crkV[CRANK_BUF];
static uint32_t crkT[CRANK_BUF];
static int      crkHead = 0, crkCnt = 0;
static float    restV = 0;                       // rustspanning met motor uit
static bool     wasRunning = false;
static float    crankMin = 0, crankRest = 0, crankHist[5] = {0, 0, 0, 0, 0};
static uint16_t crankCount = 0;
static bool     crankNew = false;

void crankLoad() {
  crankMin = prefs.getFloat("crkmin", 0);
  crankRest = prefs.getFloat("crkrest", 0);
  crankCount = prefs.getUShort("crkn", 0);
  for (int i = 0; i < 5; i++) { char k[6]; sprintf(k, "crk%d", i); crankHist[i] = prefs.getFloat(k, 0); }
}
void crankRecord(float mn, float rest) {
  crankMin = mn; crankRest = rest; crankCount++; crankNew = true;
  for (int i = 4; i > 0; i--) crankHist[i] = crankHist[i - 1];
  crankHist[0] = mn;
  prefs.putFloat("crkmin", mn); prefs.putFloat("crkrest", rest); prefs.putUShort("crkn", crankCount);
  for (int i = 0; i < 5; i++) { char k[6]; sprintf(k, "crk%d", i); prefs.putFloat(k, crankHist[i]); }
  LOG(LG("Accutest: rust %.2f V, laagst %.2f V bij starten", "Battery test: rest %.2f V, lowest %.2f V cranking"), rest, mn);
}
void battSample(uint16_t pid, float v, uint32_t t) {
  if (pid == PSEUDO_VBAT) {
    crkV[crkHead] = v; crkT[crkHead] = t;
    crkHead = (crkHead + 1) % CRANK_BUF;
    if (crkCnt < CRANK_BUF) crkCnt++;
    // rustspanning: alleen rustige metingen tellen (de dip bij het starten niet)
    if (!wasRunning) {
      if (restV <= 0) restV = v;
      else if (fabsf(v - restV) < 0.25f) restV = restV * 0.8f + v * 0.2f;
    }
  } else if (pid == 0x0C) {
    bool run = v > 400;
    if (run && !wasRunning) {                    // motor is net aangeslagen
      float mn = 99;
      for (int i = 0; i < crkCnt; i++) {
        int k = (crkHead - 1 - i + CRANK_BUF) % CRANK_BUF;
        if (t - crkT[k] > 10000) break;          // alleen de laatste 10 s
        mn = fminf(mn, crkV[k]);
      }
      if (restV > 0 && mn < 99 && restV - mn >= 0.8f) crankRecord(mn, restV);
      crkCnt = 0;
    }
    if (!run && wasRunning) restV = 0;           // motor uit: rustspanning opnieuw bepalen
    wasRunning = run;
  }
}
bool engineOff() { return elmReady && (!fresh(0x0C, 3000) || vals[0x0C] < 400); }
const char* crankVerdict(float mn, uint16_t& col) {
  if (mn <= 0)    { col = C_GREY;   return LG("Nog niet gemeten", "Not measured yet"); }
  if (mn >= 10.0f){ col = C_GREEN;  return LG("Goed", "Good"); }
  if (mn >= 9.6f) { col = C_ORANGE; return LG("Matig: laten testen", "Fair: have it tested"); }
  col = C_RED; return LG("Zwak: vervangen", "Weak: replace");
}

// ===========================================================================
//  SD-kaart en ritlogboek
// ===========================================================================
static volatile bool sdOk = false;
static volatile bool logOn = false;               // logboek open (voor de andere taken: niet zelf aan logF komen)
static volatile bool logStop = false;             // verzoek aan de OBD-taak om het logboek te sluiten
static char     sdInfo[32] = "-";      // vaste buffer: wordt vanuit een andere taak gewijzigd
static File     logF;
static String   logName;
static uint32_t logLast = 0, logLines = 0, rideStart = 0;
static const uint16_t LOG_PIDS[] = {0x0C, 0x0D, 0x11, 0x04, 0x05, 0x0F, 0x0B, 0x0E, 0x06, 0x07, PSEUDO_VBAT};

static volatile bool sdMounted = false;           // net een kaart gevonden: logboek mag starten
static volatile bool sdGone = false;              // schrijven mislukt: kaart eruit gehaald
static bool sdSpiStarted = false, sdQuiet = false;
static volatile bool rpBusy = false;               // rit terugkijken leest de kaart

void sdBegin() {
  if (!sdSpiStarted) { sdSPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS); sdSpiStarted = true; }
  // NIET automatisch formatteren: een exFAT-kaart (64 GB en groter) zou dan helemaal
  // geformatteerd worden. Dat duurt minuten (scherm lijkt vast) en wist alles.
  if (!SD.begin(PIN_SD_CS, sdSPI, 20000000, "/sd", 2, false)) { SD.end(); strcpy(sdInfo, LG("geen kaart", "no card")); if (!sdQuiet) LOG(LG("SD: geen kaart of niet leesbaar (FAT32 nodig)", "SD: no card or unreadable (needs FAT32)")); return; }
  if (!SD.exists("/HondaOBD")) SD.mkdir("/HondaOBD");
  uint32_t totMB = SD.totalBytes() / (1024 * 1024), usedMB = SD.usedBytes() / (1024 * 1024);
  uint32_t freeMB = totMB - usedMB;
  if (freeMB >= 1024) snprintf(sdInfo, sizeof(sdInfo), LG("%.1f GB vrij", "%.1f GB free"), freeMB / 1024.0f);
  else snprintf(sdInfo, sizeof(sdInfo), LG("%u MB vrij", "%u MB free"), (unsigned)freeMB);
  LOG("SD ok: %s", sdInfo);
  sdOk = true;                                            // pas nu: de OBD-taak mag het logboek openen
}
void sdUnmount(const char* why) {
  sdOk = false; logOn = false;
  if (logF) logF.close();
  SD.end();
  strncpy(sdInfo, why, sizeof(sdInfo) - 1);
  LOG("SD: %s", why);
}
// Kaart erin of eruit tijdens gebruik: elke 3 s in een eigen taak kijken (SD.begin kan
// even duren; zo lopen scherm en OBD gewoon door).
void sdTask(void*) {
  sdQuiet = true;                                         // niet elke 3 s "geen kaart" melden
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(3000));
    if (rpBusy) continue;
    if (!sdOk) {
      if (ESP.getFreeHeap() < 30000) continue;            // geheugen gaat voor Bluetooth
      sdBegin();
      if (sdOk) sdMounted = true;
    } else if (!logOn) {                                  // niet aan het schrijven: staat hij er nog?
      File d = SD.open("/HondaOBD");
      if (!d) sdUnmount(LG("kaart verwijderd", "card removed")); else d.close();
    }
  }
}

String unitTxt(const char* u) {
  if (u[0] == '*') return u[1] ? String(u + 1) : String(LG("graden", "deg"));
  return String(u);
}

void logOpen() {
  if (!sdOk || logF) return;
  uint16_t n = prefs.getUShort("logn", 0) + 1;
  prefs.putUShort("logn", n);
  char nm[32]; sprintf(nm, "/HondaOBD/rit_%04u.csv", n);
  logF = SD.open(nm, FILE_WRITE);
  LOCK(); logName = logF ? nm : ""; UNLOCK();
  if (!logF) { LOG(LG("SD: kan %s niet maken", "SD: cannot create %s"), nm); return; }
  logOn = true;
  logF.print(LG("tijd_s", "time_s"));
  for (auto p : LOG_PIDS) {
    const PidDef* d = findPid(p);
    logF.print(';'); logF.print(tr(d->name));
    String u = unitTxt(d->unit);
    if (u.length()) { logF.print(" ("); logF.print(u); logF.print(')'); }
  }
  logF.println(LG(";Versnelling;Afstand (km)", ";Gear;Distance (km)"));
  logLines = 0; logLast = millis(); rideStart = millis();
  LOG(LG("Logboek: %s", "Log: %s"), logName.c_str());
}
void logClose() { logOn = false; if (logF) { logF.close(); LOG(LG("Logboek gesloten (%u regels)", "Log closed (%u lines)"), (unsigned)logLines); } }

void logTick() {
  if (!logF || millis() - logLast < 1000) return;
  logLast = millis();
  logF.print(String((millis() - rideStart) / 1000.0f, 1));
  for (auto p : LOG_PIDS) {
    logF.print(';');
    if (supported[p] && fresh(p, 3000)) {
      String v = String(vals[p], (unsigned int)findPid(p)->dec);
      if (setLang > 0.5f) v.replace('.', ',');          // Nederlandse Excel: komma als decimaalteken
      logF.print(v);
    }
  }
  logF.print(';');
  int g = currentGear();
  if (g > 0) logF.print(g);
  logF.print(';');
  String km = String(tripKm, 2); if (setLang > 0.5f) km.replace('.', ',');
  if (logF.println(km) == 0) { sdGone = true; return; }
  if (++logLines % 10 == 0) logF.flush();
}

// ===========================================================================
//  Rit terugkijken: een logbestand van de SD-kaart inlezen als grafiek
//  (in een aparte taak, zodat scherm en OBD gewoon doorlopen)
// ===========================================================================
#define RP_N 280                                   // 1 punt per pixel van de grafiek
static int16_t  rpRpm[RP_N], rpSpd[RP_N];          // -1 = geen meting (int16: half zoveel geheugen)
static int      rpPoints = 0;
static volatile int rpState = 0;                   // 0 = niets, 1 = laden, 2 = klaar, 3 = geen ritten
static String   rpName;                            // alleen lezen als rpState == 2
static const char* rpMsg = "";
static float    rpDur = 0, rpMaxRpm = 0, rpMaxSpd = 0, rpKm = 0;
static int      rpFileIdx = 0, rpFileCount = 0;    // 0 = nieuwste rit

static int csvCol(const String& header, const char* prefix) {
  int col = 0, start = 0;
  while (start <= (int)header.length()) {
    int end = header.indexOf(';', start); if (end < 0) end = header.length();
    if (header.substring(start, end).startsWith(prefix)) return col;
    col++; start = end + 1;
  }
  return -1;
}
static float csvVal(const String& line, int col) {
  if (col < 0) return NO_VAL;
  int c = 0, start = 0;
  while (c < col) { int p = line.indexOf(';', start); if (p < 0) return NO_VAL; start = p + 1; c++; }
  int end = line.indexOf(';', start); if (end < 0) end = line.length();
  String v = line.substring(start, end); v.trim();
  if (!v.length()) return NO_VAL;
  v.replace(',', '.');
  return v.toFloat();
}

void replayLoad(int idx) {
  rpState = 1; rpMsg = LG("Laden...", "Loading...");
  if (!sdOk) { rpMsg = LG("Geen SD-kaart", "No SD card"); rpState = 3; return; }
  std::vector<String> names;
  File dir = SD.open("/HondaOBD");
  if (dir) {
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
      String n = f.name(); int sl = n.lastIndexOf('/'); if (sl >= 0) n = n.substring(sl + 1);
      if (n.startsWith("rit_") && n.endsWith(".csv") && f.size() > 200) names.push_back(n);
      f.close();
    }
    dir.close();
  }
  std::sort(names.begin(), names.end(), [](const String& a, const String& b) { return b < a; });   // nieuwste eerst
  rpFileCount = names.size();
  if (!rpFileCount) { rpMsg = LG("Nog geen ritten op de SD-kaart", "No trips on the SD card yet"); rpState = 3; return; }
  idx = constrain(idx, 0, rpFileCount - 1);
  rpFileIdx = idx;
  rpName = names[idx];
  // (een rit die nu loopt is gedeeltelijk zichtbaar: het logboek schrijft elke 10 s weg)
  File f = SD.open("/HondaOBD/" + rpName, FILE_READ);
  if (!f) { rpMsg = LG("Kan bestand niet openen", "Cannot open file"); rpState = 3; return; }
  // 1e ronde: regels tellen
  int lines = 0; uint8_t buf[256];
  while (f.available()) { int n = f.read(buf, sizeof(buf)); for (int i = 0; i < n; i++) if (buf[i] == '\n') lines++; }
  int rows = lines - 1;
  if (rows < 2) { f.close(); rpMsg = LG("Rit te kort", "Trip too short"); rpState = 3; return; }
  f.seek(0);
  String header = f.readStringUntil('\n');
  int cT = max(csvCol(header, "tijd_s"), csvCol(header, "time_s"));             // logboek in beide talen
  int cR = max(csvCol(header, "Toerental"), csvCol(header, "Engine speed"));
  int cS = max(csvCol(header, "Snelheid"), csvCol(header, "Speed")), cK = max(csvCol(header, "Afstand"), csvCol(header, "Distance"));
  rpPoints = min(rows, RP_N);
  for (int i = 0; i < rpPoints; i++) { rpRpm[i] = -1; rpSpd[i] = -1; }
  rpMaxRpm = rpMaxSpd = rpDur = rpKm = 0;
  // 2e ronde: per grafiekpunt het hoogste toerental en de hoogste snelheid
  for (int r = 0; r < rows && f.available(); r++) {
    String line = f.readStringUntil('\n');
    int b = (int)((long)r * rpPoints / rows);
    float rpm = csvVal(line, cR), spd = csvVal(line, cS), tt = csvVal(line, cT), km = csvVal(line, cK);
    if (rpm > NO_VAL / 2) { rpRpm[b] = max(rpRpm[b], (int16_t)rpm); rpMaxRpm = fmaxf(rpMaxRpm, rpm); }
    if (spd > NO_VAL / 2) { rpSpd[b] = max(rpSpd[b], (int16_t)spd); rpMaxSpd = fmaxf(rpMaxSpd, spd); }
    if (tt > NO_VAL / 2) rpDur = tt;
    if (km > NO_VAL / 2) rpKm = km;
    if ((r & 63) == 0) vTaskDelay(1);                    // andere taken laten werken
  }
  f.close();
  rpState = 2;
}
void replayTask(void* p) {
  replayLoad((int)(intptr_t)p);
  rpBusy = false;
  vTaskDelete(NULL);
}
void replayRequest(int idx) {
  if (rpBusy) return;
  rpBusy = true; rpState = 1;
  if (xTaskCreatePinnedToCore(replayTask, "replay", 6144, (void*)(intptr_t)idx, 1, nullptr, 0) != pdPASS) {
    rpBusy = false; rpMsg = LG("Te weinig geheugen", "Not enough memory"); rpState = 3;
  }
}

// ===========================================================================
//  Automatisch dimmen met de lichtsensor
// ===========================================================================
static int ldrRaw = 0, blNow = BL_MAX, blTarget = BL_MAX;
static bool saverOn = false;             // schermbeveiliging actief
static float ldrAvg = -1;
// Lichtsensor een paar keer uitlezen en middelen (de eerste ADC-meting is vaak te hoog)
int ldrSample() {
#if BOARD_S3
  return 0;                                            // geen lichtsensor
#else
  long sum = 0;
  analogRead(PIN_LDR);                                 // eerste meting weggooien
  for (int i = 0; i < 8; i++) { sum += analogRead(PIN_LDR); delayMicroseconds(200); }
  return (int)(sum / 8);
#endif
}
int ldrToBrightness(float v) {
  if (BOARD_S3) return BL_MAX;
  float f = (v - LDR_BRIGHT) / (float)max(LDR_DARK - LDR_BRIGHT, 1);   // 0 = licht, 1 = donker
  f = constrain(f, 0.0f, 1.0f);
  return BL_MAX - (int)(f * (BL_MAX - BL_MIN));
}
// Al tijdens het opstarten de juiste helderheid bepalen, zodat het scherm na het
// opstarten niet ineens van helderheid verspringt
void dimPrime() {
  ldrRaw = ldrSample();
  ldrAvg = ldrRaw;
  blTarget = setDimAuto > 0.5f ? ldrToBrightness(ldrAvg) : BL_MAX;
  if (!BOARD_S3) Serial.printf(LG("Lichtsensor bij start: %d -> helderheid %d\n", "Light sensor at boot: %d -> brightness %d\n"), ldrRaw, blTarget);
}

void dimTick() {
  static uint32_t last = 0;
  if (quietBoot) return;                               // stille controle: verlichting blijft uit
  if (millis() - last < 40) return;
  last = millis();
  static uint8_t n = 0;
  if (++n >= 6) {                                      // sensor elke ~250 ms
    n = 0;
    ldrRaw = ldrSample();
    ldrAvg = ldrAvg < 0 ? ldrRaw : ldrAvg * 0.9f + ldrRaw * 0.1f;      // rustig volgen
    int t = setDimAuto > 0.5f ? ldrToBrightness(ldrAvg) : BL_MAX;
    if (abs(t - blTarget) >= 6 || t == BL_MAX) blTarget = t;   // kleine schommelingen negeren
  }
  if (saverOn) return;                                 // schermbeveiliging houdt zijn eigen helderheid
  // vloeiend naar de doelhelderheid: maximaal 3 stapjes per 40 ms
  if (blNow != blTarget) {
    int d = blTarget - blNow;
    blNow += constrain(d, -3, 3);
    lcd.setBrightness(blNow);
  }
}

// ===========================================================================
//  Achtergrond: verloop van donker- naar lichtgrijs (met dithering tegen strepen)
// ===========================================================================
static uint16_t gradBase[H];      // grijsniveau 0..31 per schermregel
static uint8_t  gradFrac[H];      // fractie 0..15 voor dithering
static const uint8_t BAYER4[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
static uint16_t rowBuf[W];

static inline uint16_t grey565(int l5) {          // neutraal grijs: groen 6 bit = 2 x 5 bit
  if (l5 > 31) l5 = 31;
  return (uint16_t)((l5 << 11) | ((l5 << 1) << 5) | l5);
}

void buildGradient() {
  for (int y = 0; y < H; y++) {
    int v = GRAD_TOP + (GRAD_BOT - GRAD_TOP) * y / (H - 1);      // 0..255
    int level = v * 31 * 16 / 255;                                // 0..31 in 1/16 stapjes
    gradBase[y] = level >> 4;
    gradFrac[y] = level & 15;
  }
}

static inline uint16_t gradColor(int y) {         // zonder patroon: groen heeft 6 bits, dus fijnere stapjes
  int v = GRAD_TOP + (GRAD_BOT - GRAD_TOP) * y / (H - 1);
  return (uint16_t)(((v >> 3) << 11) | ((v >> 2) << 5) | (v >> 3));
}

void drawBackground() {
#if !GRAD_DITHER
  for (int r = 0; r < BAND && Y0 + r < H; r++) cv.drawFastHLine(0, r, W, gradColor(Y0 + r));
  return;
#endif
  for (int r = 0; r < BAND; r++) {
    int y = Y0 + r;
    if (y >= H) break;
    uint16_t lo = grey565(gradBase[y]), hi = grey565(gradBase[y] + 1);
    const uint8_t* bay = BAYER4[y & 3];
    for (int x = 0; x < W; x++) rowBuf[x] = gradFrac[y] > bay[x & 3] ? hi : lo;
    cv.pushImage(0, r, W, 1, (const lgfx::rgb565_t*)rowBuf);
  }
}

// ===========================================================================
//  Tekenhulpjes (alle y-coordinaten zijn schermcoordinaten; YY() rekent om)
// ===========================================================================
static inline void blendPx(int x, int y, uint16_t c, float a);   // staat verderop
// ---- zachte tekst: de FreeSans-lettertypes worden met eigen, anti-aliased tekens
//      getekend (aafonts.h). Zelfde maten en breedtes, maar zonder trapjes.
const AAFont* aaFontFor(Font f) {
  if (f == F_9)   return &AF_9;
  if (f == F_12)  return &AF_12;
  if (f == F_B9)  return &AF_B9;
  if (f == F_B12) return &AF_B12;
  if (f == F_B18) return &AF_B18;
  if (f == F_B24) return &AF_B24;
  return nullptr;
}
int aaTextW(const AAFont* af, const char* s) {
  int w = 0;
  for (; *s; s++) if (*s >= af->first && *s <= af->last) w += af->g[*s - af->first].adv;
  return w;
}
// tekst met de linkerkant op x en de basislijn op yBase (schermcoordinaten)
void aaText(const AAFont* af, const char* s, int x, int yBase, uint16_t col) {
  static const float A[16] = {0, 1 / 15.f, 2 / 15.f, 3 / 15.f, 4 / 15.f, 5 / 15.f, 6 / 15.f, 7 / 15.f,
                              8 / 15.f, 9 / 15.f, 10 / 15.f, 11 / 15.f, 12 / 15.f, 13 / 15.f, 14 / 15.f, 1};
  for (; *s; s++) {
    if (*s < af->first || *s > af->last) continue;
    const AAGl& g = af->g[*s - af->first];
    if (g.w) {
      int gx = x + g.xo, gy = yBase + g.yo, rb = (g.w + 1) / 2;
      int ya = max(gy, Y0), yb = min(gy + (int)g.h, Y0 + BAND);
      for (int y = ya; y < yb; y++) {
        const uint8_t* row = af->bmp + g.off + (y - gy) * rb;
        for (int i = 0; i < g.w; i++) {
          uint8_t a = (i & 1) ? (row[i >> 1] & 15) : (row[i >> 1] >> 4);
          if (a) blendPx(gx + i, y, col, A[a]);
        }
      }
    }
    x += g.adv;
  }
}
// zelfde uitlijning als LovyanGFX (links/midden/rechts, boven/midden/basislijn)
void aaTextD(const AAFont* af, const char* s, int x, int y, uint16_t col, textdatum_t d) {
  int h = d & 3, v = d & ~3;
  if (h) { int w = aaTextW(af, s); x -= h == 1 ? w / 2 : w; }
  if (v == 0) y += af->asc;                     // boven
  else if (v == 4) y += af->capH / 2;           // midden
  else if (v == 8) y -= 0;                      // onder: hier gelijk aan de basislijn
  aaText(af, s, x, y, col);
}

int textW(const String& s, Font f) {
  const AAFont* af = aaFontFor(f);
  if (af) return aaTextW(af, s.c_str());
  cv.setFont(f); return cv.textWidth(s.c_str());
}

void txt(const String& s, int x, int y, Font f, uint16_t col, textdatum_t d, bool shadow = false) {
  const AAFont* af = aaFontFor(f);
  if (af) {
#if TEXT_SHADOW
    if (shadow) aaTextD(af, s.c_str(), x + 2, y + 2, C_BLACK, d);
#endif
    aaTextD(af, s.c_str(), x, y, col, d);
    return;
  }
  cv.setFont(f);
  cv.setTextDatum(d);
#if TEXT_SHADOW
  if (shadow) { cv.setTextColor(C_BLACK); cv.drawString(s.c_str(), x + 2, YY(y) + 2); }
#endif
  cv.setTextColor(col);                   // zonder achtergrondkleur = transparant
  cv.drawString(s.c_str(), x, YY(y));
}
void textAt(const String& s, int x, int y, Font f, uint16_t col, bool sh = false)   { txt(s, x, y, f, col, textdatum_t::baseline_left, sh); }
void rightText(const String& s, int xr, int y, Font f, uint16_t col, bool sh = false) { txt(s, xr, y, f, col, textdatum_t::baseline_right, sh); }
// Past een tekst niet in maxW pixels, dan een lettermaat kleiner (tot de kleinste)
void fitText(const String& s, int x, int y, Font f, uint16_t col, textdatum_t d, int maxW, bool sh = false) {
  while (textW(s, f) > maxW) {
    if (f == F_B24) f = F_B18; else if (f == F_B18) f = F_B12; else if (f == F_B12) f = F_B9; else if (f == F_12) f = F_9;
    else { aaTextD(&AF_S, s.c_str(), x, y - 1, col, d); return; }
  }
  txt(s, x, y, f, col, d, sh);
}
// Namen in een lijst: op 1 pagina allemaal even groot. De langste naam bepaalt de maat (rowNeed); bij een nieuwe
// pagina meet render() eerst een keer, zodat er niets verspringt.
static uint8_t rowLvl = 0;                      // 0 = gewoon, 1 = kleiner, 2 = kleinste
static volatile uint8_t rowNeed = 0;
void rowLabel(const String& s, int x, int y, Font f, uint16_t col, int maxW) {
  uint8_t n = f == F_12 ? 0 : 1;
  while (n < 2 && textW(s, n ? F_9 : F_12) > maxW) n++;
  if (n > rowNeed) rowNeed = n;
  if (rowLvl > n) n = rowLvl;
  if (n == 2) aaTextD(&AF_S, s.c_str(), x, y - 1, col, textdatum_t::baseline_left);
  else textAt(s, x, y, n ? F_9 : F_12, col);
}
void centerTextAt(const String& s, int x, int y, Font f, uint16_t col, bool sh = false, int maxW = W - 8) { fitText(s, x, y, f, col, textdatum_t::baseline_center, maxW, sh); }
void centerText(const String& s, int y, Font f, uint16_t col, bool sh = false)      { centerTextAt(s, W / 2, y, f, col, sh); }

int unitW(const char* u, Font f) {
  if (u[0] == '*') return 9 + textW(String(u + 1), f);
  return textW(String(u), f);
}
void drawUnit(const char* u, int x, int y, Font f, uint16_t col) {
  if (u[0] == '*') {
    aaRing(x + 3, y - 13, 3, 0.75f, col);                // zacht gradenteken
    textAt(String(u + 1), x + 9, y, f, col);
  } else textAt(String(u), x, y, f, col);
}

String fmtVal(uint16_t pid) {
  const PidDef* p = findPid(pid);
  if (!p || valTime[pid] == 0) return "--";
  return String(vals[pid], (unsigned int)p->dec);
}
uint16_t tempColor(float t) {
  if (t < 60) return C_CYAN;
  if (t < COOLANT_HOT) return C_TEXT;
  return C_RED;
}

// Logo met "lichter"-menging: zwart wordt achtergrond, wit blijft wit
void drawLogo(int x, int y, int scale) {
#if HAS_LOGO
  for (int j = 0; j < LOGO_H; j++) {
    int sy = y + j * scale;
    if (sy + scale <= Y0 || sy >= Y0 + BAND) continue;
    uint16_t bg = gradColor(constrain(sy, 0, H - 1));
    int br = bg >> 11, bgG = (bg >> 5) & 63, bb = bg & 31;
    for (int i = 0; i < LOGO_W; i++) {
      uint16_t c = pgm_read_word(&logo_bitmap[j * LOGO_W + i]);
      int r = max((int)(c >> 11), br), g = max((int)((c >> 5) & 63), bgG), b = max((int)(c & 31), bb);
      if (r == br && g == bgG && b == bb) continue;               // niets lichter dan de achtergrond
      cv.fillRect(x + i * scale, YY(sy), scale, scale, (uint16_t)((r << 11) | (g << 5) | b));
    }
  }
#endif
}

void drawHeader(const String& title) {
  cv.fillRect(0, YY(0), W, 30, C_DKGREY);
  cv.fillRect(0, YY(0), 5, 30, C_HONDA);
  cv.fillRect(0, YY(30), W, 2, C_HONDA);
  textAt(title, 12, 22, F_B12, C_TEXT);
  String pn = String(pageIdx + 1) + "/" + String(pages.size());
  int px = 314 - textW(pn, F_9);
  textAt(pn, px, 21, F_9, C_GREY);
  cv.fillCircle(px - 11, YY(15), 5, elmReady ? C_GREEN : C_ORANGE);
}

void drawBar(int y, const char* label, float pct, bool valid, uint16_t col, const String& valTxt) {
  textAt(label, 4, y + 14, F_9, C_GREY);
  cv.fillRect(96, YY(y), 170, 18, C_PANEL);
  cv.drawRect(96, YY(y), 170, 18, C_DKGREY);
  if (valid) {
    int w = constrain((int)(pct * 166 / 100), 0, 166);
    cv.fillRect(98, YY(y + 2), w, 14, col);
  }
  if (valid && valTxt.endsWith("*C")) {                     // met gradenteken
    int uw = unitW("*C", F_B9);
    rightText(valTxt.substring(0, valTxt.length() - 2), 316 - uw - 2, y + 14, F_B9, C_TEXT);
    drawUnit("*C", 316 - uw, y + 14, F_B9, C_TEXT);
  } else rightText(valid ? valTxt : String("--"), 316, y + 14, F_B9, C_TEXT);
}

// ===========================================================================
//  Pagina's
// ===========================================================================
// Bewegende Honda-rode streep: een lichtpunt glijdt heen en weer, sneller bij hoger toerental
// Positie van het lichtpunt: 1 keer per beeld bijgewerkt (op core 1), zodat beide
// cores in hetzelfde beeld dezelfde positie tekenen.
static float sweepPos = 0;
static float peakRpm = 0;
// ---- Vloeiende wijzers -------------------------------------------------------
// OBD levert maar een paar metingen per seconde. Elk beeld schuift de wijzer een stukje
// naar de laatste meting, plus een korte voorspelling (stijgt/daalt het toerental?),
// zodat hij net als een echte meter vloeiend beweegt zonder achter te lopen.
// De wijzer gedraagt zich als een echte meter: een veer met demping trekt hem naar
// de meting (plus een voorspelling van waar het toerental heen gaat). De veer is zo
// afgestemd dat de wijzer ongeveer net zo lang onderweg is als de tijd tot de volgende
// meting: hij beweegt dus doorlopend, in plaats van snel te springen en dan stil te staan.
#define NEEDLE_SETTLE  3.2f     // hoger = sneller bij de meting (minder vloeiend), lager = trager
#define NEEDLE_DAMP    0.88f    // demping: 1 = geen doorschieten, lager = iets veren zoals een echte naald
#define PREDICT_FRAC   1.0f     // hoe ver vooruit (x de tijd tussen metingen) hij doorloopt
#define PREDICT_GAIN   0.8f     // hoeveel van de voorspelling wordt gebruikt
// (SmoothVal staat in cyd_types.h, zodat de Arduino IDE het type kent)
static SmoothVal smRpm, smSpd, smTmp;
void smoothSample(uint16_t pid, float v, uint32_t t) {          // vanuit de OBD-taak
  SmoothVal* s = pid == 0x0C ? &smRpm : (pid == 0x0D ? &smSpd : (pid == 0x05 ? &smTmp : nullptr));
  if (!s) return;
  if (s->lastT && t > s->lastT) {
    float iv = (float)(t - s->lastT);
    if (iv > 40 && iv < 1500) {
      s->interval = s->interval * 0.7f + iv * 0.3f;                     // rustig bijhouden
      s->slope = s->slope * 0.5f + (v - s->last) / iv * 0.5f;           // stijging gemiddeld: minder schokkerig
    } else s->slope = 0;
  }
  s->prev = s->last; s->prevT = s->lastT;
  s->last = v; s->lastT = t;
}
static void smoothStep(SmoothVal& s, float dt, float vmax) {
  if (!s.lastT) return;
  if (!s.init) { s.shown = s.last; s.vel = 0; s.init = true; }
  float target = s.last;
  if (s.prevT && s.lastT > s.prevT && s.lastT - s.prevT < 1500) {
    float ahead = frameMs > s.lastT ? fminf((float)(frameMs - s.lastT), s.interval * PREDICT_FRAC) : 0;
    if (ahead > 0) target += s.slope * ahead * PREDICT_GAIN;
  }
  target = constrain(target, 0.0f, vmax);
  float w = constrain(NEEDLE_SETTLE * 1000.0f / fmaxf(s.interval, 60.0f), 6.0f, 45.0f);   // rad/s
  for (float left = dt; left > 0; left -= 8) {              // kleine stapjes: altijd stabiel
    float h = fminf(left, 8.0f) / 1000.0f;
    float acc = w * w * (target - s.shown) - 2 * NEEDLE_DAMP * w * s.vel;
    s.vel += acc * h;
    s.shown += s.vel * h;
  }
  if (s.shown < 0)    { s.shown = 0;    if (s.vel < 0) s.vel = 0; }     // aanslag
  if (s.shown > vmax) { s.shown = vmax; if (s.vel > 0) s.vel = 0; }
}
static float rpmShown = 0, spdShown = 0, tmpShown = 40;
void needleTick() {
  static uint32_t last = 0;
  float dt = last ? (float)(frameMs - last) : 0;
  last = frameMs;
  dt = fminf(dt, 200.0f);
  smoothStep(smRpm, dt, RPM_MAX);
  smoothStep(smSpd, dt, 250);
  smoothStep(smTmp, dt, 130);
  rpmShown = (elmReady && valTime[0x0C]) ? smRpm.shown : 0;
  spdShown = (elmReady && valTime[0x0D]) ? smSpd.shown : 0;
  tmpShown = valTime[0x05] ? smTmp.shown : 40;
  if (!elmReady) { smRpm.init = smSpd.init = false; }
  if (sweepActive) { rpmShown = gswRpm; spdShown = gswSpd; tmpShown = gswTmp; }
}

void peakTick() {
  static uint32_t peakT = 0, last = 0;
  float rpm = (elmReady && fresh(0x0C, 2000)) ? vals[0x0C] : 0;
  uint32_t dt = last ? frameMs - last : 0;
  last = frameMs;
  if (rpm >= peakRpm) { peakRpm = rpm; peakT = frameMs; }
  else if (frameMs - peakT > PEAK_HOLD_MS) peakRpm = fmaxf(rpm, peakRpm - PEAK_FALL * dt);
}

void sweepTick() {
  static int dir = 1;
  static uint32_t last = 0;
  uint32_t now = frameMs;
  float dt = last ? (now - last) : 0;
  last = now;
  float rpm = valTime[0x0C] ? vals[0x0C] : 0;
  float speed = 0.08f + rpm / RPM_MAX * 0.45f;              // pixels per ms
  sweepPos += dir * speed * dt;
  if (sweepPos > W) { sweepPos = W; dir = -1; }
  if (sweepPos < 0) { sweepPos = 0; dir = 1; }
}

void drawSweep(int y, int h, float rpm) {
  if (y + h <= Y0 || y >= Y0 + BAND) return;                // niet in deze strook
  cv.fillRect(0, YY(y), W, h, C_HONDA_DK);
  float pos = sweepPos;
  const int R = 40;
  for (int i = -R; i <= R; i++) {
    int x = (int)pos + i;
    if (x < 0 || x >= W) continue;
    float a = 1.0f - fabsf((float)i) / R;                    // 0 aan de rand, 1 in het midden
    a = a * a;
    int r = 12 + (int)(19 * a);                               // donkerrood -> fel rood
    int g = (int)(30 * a * a);                                // in het hart een beetje oranje-wit
    int b = (int)(10 * a * a * a);
    cv.drawFastVLine(x, YY(y), h, (uint16_t)((r << 11) | (g << 5) | b));
  }
}

static inline uint16_t mix565(uint16_t c, uint16_t bg, float a);   // staat verderop
void drawDash() {
  bool hasRpm = valTime[0x0C], hasSpd = valTime[0x0D];
  float rpm = hasRpm ? rpmShown : 0;                          // vloeiend
  bool shiftZone = rpm >= RPM_SHIFT;

  // --- toerenbalk met maatstreepjes
  cv.fillRect(0, YY(0), W, 22, C_PANEL);
  float wf = constrain(rpm / RPM_MAX * (W - 4), 0.0f, (float)(W - 4));
  int w = (int)wf;
  uint16_t bc = rpm < RPM_SHIFT - 1500 ? C_GREEN : (rpm < RPM_SHIFT ? C_YELLOW : C_RED);
  cv.fillRect(2, YY(2), w, 18, bc);
  if (w < W - 4 && wf - w > 0.03f) cv.fillRect(2 + w, YY(2), 1, 18, mix565(bc, C_PANEL, wf - w));   // zachte rand
  for (int k = 1000; k < RPM_MAX; k += 1000) {
    int x = 2 + (int)(k / RPM_MAX * (W - 4));
    cv.drawFastVLine(x, YY(14), 8, C_GREY);
  }
  int xs = 2 + (int)(RPM_SHIFT / RPM_MAX * (W - 4));          // rode zone markeren
  cv.drawFastVLine(xs, YY(0), 22, C_HONDA);
  if (peakRpm > 1500 && peakRpm > rpm + 50) {                 // piekmarkering
    int xp = 2 + constrain((int)(peakRpm / RPM_MAX * (W - 4)), 0, W - 6);
    cv.fillRect(xp - 1, YY(2), 3, 18, C_WHITE);
  }

  // --- bewegende Honda-rode streep
  drawSweep(23, 4, rpm);

  // --- snelheid en toerental in Honda-rood
  rightText(hasSpd ? String((int)vals[0x0D]) : String("--"), 148, 88, F_B24, C_WHITE, true);
  rightText("km/h", 148, 112, F_9, C_GREY);
  // scheidingslijn: Honda-rood, naar boven en onder vervagend
  for (int y = 36; y < 118; y++) {
    float a = 1.0f - fabsf(y - 77) / 41.0f;
    cv.drawFastHLine(158, YY(y), 3, (uint16_t)(((int)(6 + 22 * a) << 11)));
  }
  rightText(hasRpm ? String((int)(rpm / 10) * 10) : String("--"), 314, 88, F_B24,
            shiftZone ? C_HONDA : C_WHITE, true);          // rood in de schakelzone
  rightText("rpm", 314, 112, F_9, C_GREY);

  // --- gas en motortemperatuur
  float thr = valTime[0x11] ? relThrottle() : 0;
  drawBar(128, LG("Gas", "Throttle"), thr, valTime[0x11], C_HONDA, String((int)thr) + "%");
  float ct = vals[0x05];
  float ctPct = (ct - TEMP_BAR_MIN) * 100.0f / (TEMP_BAR_MAX - TEMP_BAR_MIN);
  drawBar(152, LG("Motortemp", "Coolant"), ctPct, valTime[0x05], valTime[0x05] ? tempColor(ct) : C_GREY,
          String((int)ct) + "*C");

  // --- onderbalk met rode accentlijn
  cv.fillRect(0, YY(180), W, 2, C_HONDA);
  if (!elmReady) {
    cv.fillCircle(12, YY(212), 6, connColor);
    textAt(connStatus, 26, 218, F_9, C_TEXT, true);
    return;
  }
  if (coldWarn()) {                                           // koude motor gaat voor schakeladvies
    cv.fillRoundRect(2, YY(186), 316, 52, 8, 0x0010);
    cv.drawRoundRect(2, YY(186), 316, 52, 8, C_CYAN);
    centerText(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 210, F_B12, C_CYAN, true);
    centerText(LG("rustig aan tot ", "take it easy until ") + String((int)COLD_TEMP) + LG(" graden", " deg"), 230, F_9, C_TEXT);
    return;
  }
  if (advice != ADV_NONE) {
    bool up = advice == ADV_UP;
    uint16_t c = up ? C_GREEN : C_ORANGE;
    cv.fillRoundRect(2, YY(186), 316, 52, 8, up ? 0x0320 : 0x6200);
    cv.drawRoundRect(2, YY(186), 316, 52, 8, c);
    int ax = 34, ay = 212;
    if (up) cv.fillTriangle(ax - 14, YY(ay + 11), ax + 14, YY(ay + 11), ax, YY(ay - 13), c);
    else    cv.fillTriangle(ax - 14, YY(ay - 11), ax + 14, YY(ay - 11), ax, YY(ay + 13), c);
    centerText(up ? "SHIFT UP" : "SHIFT DOWN", 224, F_B18, C_TEXT);
    return;
  }
  // inlaatlucht links
  textAt(LG("Inlaat", "Intake"), 4, 220, F_9, C_GREY);
  if (valTime[0x0F]) {
    String v = String((int)vals[0x0F]);
    textAt(v, 60, 224, F_B18, C_TEXT, true);
    drawUnit("*C", 60 + textW(v, F_B18) + 3, 224, F_9, C_GREY);      // kleine eenheid
  } else textAt("--", 60, 224, F_B18, C_GREY);
  // versnelling in het midden
  cv.fillRoundRect(134, YY(186), 50, 50, 8, C_PANEL);
  cv.drawRoundRect(134, YY(186), 50, 50, 8, C_HONDA);
  txt(gearTxt(), 159, 226, F_B24, C_WHITE, textdatum_t::baseline_center, true);
  // accu rechts
  textAt(LG("Accu", "Batt"), 192, 220, F_9, C_GREY);
  if (valTime[PSEUDO_VBAT]) {
    float v = vals[PSEUDO_VBAT];
    uint16_t c = (v < 12.0f || v > 14.9f) ? C_ORANGE : C_TEXT;
    rightText(String(v, 1), 303, 224, F_B18, c, true);
    textAt("V", 305, 224, F_9, C_GREY);                              // kleine eenheid
  } else rightText("--", 314, 224, F_B18, C_GREY);
}

// ===========================================================================
//  Dashboard 2: in de stijl van de Honda S2000
//  Boog met oranje toerensegmenten en rode zone, grote rode LCD-cijfers,
//  oranje waarden eronder, groene pijlen als schakeladvies.
// ===========================================================================
static uint8_t dashStyle = 1;            // 1 = S2000 (standaard), 0 = tweede dashboard (lang drukken wisselt)

#define S2K_CX    160
#define S2K_CY    200
#define S2K_RIN   146
#define S2K_ROUT  161
#define S2K_GROW  8           // segmenten worden naar rechts toe langer, zoals bij de S2000
                              // (rechts: 160 + 169 x cos 20 = 319, net binnen het scherm)
#define S2K_A0    160.0f      // hoek bij 0 toeren (graden)
#define S2K_SPAN  140.0f      // boog van 160 naar 20 graden
#define S2K_N     70          // aantal segmenten

static constexpr uint16_t C_S2K_RED  = 0xF904;   // fel LCD-rood
static constexpr uint16_t C_S2K_GHOST = 0x2000;  // uitgeschakelde LCD-segmenten
static constexpr uint16_t C_S2K_ORG  = 0xFC40;   // oranje uitlezing
static constexpr uint16_t C_S2K_OFF  = 0x2080;   // uitgeschakeld toerensegment

struct Seg { int16_t x[4], y[4], ymin, ymax; };
static Seg s2kSeg[S2K_N];
static bool s2kReady = false;

float s2kAngle(float rpm) { return S2K_A0 - rpm / RPM_MAX * S2K_SPAN; }

void s2kInit() {
  float step = S2K_SPAN / S2K_N;
  for (int i = 0; i < S2K_N; i++) {
    float f = (float)i / (S2K_N - 1);
    float ac = S2K_A0 - (i + 0.5f) * step;
    float a0 = (ac + step * 0.3f) * DEG_TO_RAD, a1 = (ac - step * 0.3f) * DEG_TO_RAD;
    float r1 = S2K_RIN, r2 = S2K_ROUT + f * S2K_GROW;
    Seg& s = s2kSeg[i];
    s.x[0] = S2K_CX + r1 * cosf(a0); s.y[0] = S2K_CY - r1 * sinf(a0);
    s.x[1] = S2K_CX + r2 * cosf(a0); s.y[1] = S2K_CY - r2 * sinf(a0);
    s.x[2] = S2K_CX + r2 * cosf(a1); s.y[2] = S2K_CY - r2 * sinf(a1);
    s.x[3] = S2K_CX + r1 * cosf(a1); s.y[3] = S2K_CY - r1 * sinf(a1);
    s.ymin = min(min(s.y[0], s.y[1]), min(s.y[2], s.y[3]));
    s.ymax = max(max(s.y[0], s.y[1]), max(s.y[2], s.y[3]));
  }
  s2kReady = true;
}

uint16_t s2kSegColor(int i) {
  float segRpm = (i + 0.5f) / S2K_N * RPM_MAX;
  if (segRpm >= RPM_SHIFT) return C_S2K_RED;
  float f = (float)i / S2K_N;                        // donkeroranje -> geeloranje
  int r = 28 + (int)(3 * f), g = 22 + (int)(22 * f), b = 0;
  return (uint16_t)((r << 11) | (g << 5) | b);
}


// Kleur met dekking a (0..1) over zwart
// Mengt kleur c met dekking a over wat er al op de pixel staat
static inline uint16_t mix565(uint16_t c, uint16_t bg, float a) {
  int r = (bg >> 11) + (int)(((int)(c >> 11) - (int)(bg >> 11)) * a + 0.5f);
  int g = ((bg >> 5) & 63) + (int)(((int)((c >> 5) & 63) - (int)((bg >> 5) & 63)) * a + 0.5f);
  int b = (bg & 31) + (int)(((int)(c & 31) - (int)(bg & 31)) * a + 0.5f);
  return (uint16_t)((constrain(r, 0, 31) << 11) | (constrain(g, 0, 63) << 5) | constrain(b, 0, 31));
}
// Snel: rechtstreeks in de tekenbuffer (geen drawPixel). Geen grenscontrole: alleen
// aanroepen met x in 0..W-1 en y binnen de huidige strook.
static inline void putPx(int x, int y, uint16_t c) { curBuf[(y - Y0) * W + x] = (uint16_t)((c >> 8) | (c << 8)); }
static inline uint16_t getPx(int x, int y) { uint16_t v = curBuf[(y - Y0) * W + x]; return (uint16_t)((v >> 8) | (v << 8)); }

// Snelle atan2 in graden (fout < 0,001 graad), veel sneller dan atan2f
static inline float fastAtan2Deg(float y, float x) {
  float ax = fabsf(x), ay = fabsf(y);
  float mx = fmaxf(ax, ay);
  if (mx < 1e-6f) return 0;
  float a = fminf(ax, ay) / mx, s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (ay > ax) r = 1.57079637f - r;
  if (x < 0) r = 3.14159274f - r;
  if (y < 0) r = -r;
  return r * 57.2957795f;
}

static inline void blendPx(int x, int y, uint16_t c, float a) {      // y = schermcoordinaat
  if (x < 0 || x >= W || y < Y0 || y >= Y0 + BAND || a <= 0.03f) return;
  if (!curBuf) { cv.drawPixel(x, y - Y0, c); return; }
  if (a >= 0.97f) { putPx(x, y, c); return; }
  putPx(x, y, mix565(c, getPx(x, y), a));
}
// Rechthoek met zachte randen op niet-hele pixels: x en breedte w, van yTop tot yBot
// (schermcoordinaten). Voor balkjes die precies verdeeld moeten zijn.
void aaBox(float x, float yTop, float w, float yBot, uint16_t c) {
  int ya = max((int)floorf(yTop), Y0), yb = min((int)ceilf(yBot), Y0 + BAND);
  int xa = max((int)floorf(x), 0), xb = min((int)ceilf(x + w), W);
  for (int yy = ya; yy < yb; yy++) {
    float cy = fminf((float)(yy + 1), yBot) - fmaxf((float)yy, yTop);
    if (cy <= 0) continue;
    if (cy > 1) cy = 1;
    for (int xx = xa; xx < xb; xx++) {
      float cx = fminf((float)(xx + 1), x + w) - fmaxf((float)xx, x);
      if (cx > 0) blendPx(xx, yy, c, cx * cy);
    }
  }
}

// Ring met zachte randen (straal r, halve dikte hw), schermcoordinaten
void aaRing(float cx, float cy, float r, float hw, uint16_t c) {
  int xa = max((int)floorf(cx - r - hw - 1), 0), xb = min((int)ceilf(cx + r + hw + 1), W - 1);
  int ya = max((int)floorf(cy - r - hw - 1), Y0), yb = min((int)ceilf(cy + r + hw + 1), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++)
    for (int x = xa; x <= xb; x++) {
      float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
      float a = hw + 0.5f - fabsf(sqrtf(dx * dx + dy * dy) - r);
      if (a > 0) blendPx(x, y, c, fminf(a, 1.0f));
    }
}

// Gevulde cirkel met zachte rand
void aaDisc(float cx, float cy, float r, uint16_t c) {
  int ya = max((int)floorf(cy - r - 1), Y0), yb = min((int)ceilf(cy + r + 1), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = y - cy;
    if (fabsf(dy) > r + 0.5f) continue;
    float h = r * r - dy * dy;
    float xe = h > 0 ? sqrtf(h) : 0;
    int in0 = (int)ceilf(cx - xe + 1), in1 = (int)floorf(cx + xe - 1);
    if (in1 >= in0) cv.drawFastHLine(max(in0, 0), y - Y0, min(in1, W - 1) - max(in0, 0) + 1, c);
    int e0 = (int)floorf(cx - xe - 1.5f), e1 = (int)ceilf(cx + xe + 1.5f);
    for (int x = e0; x <= e1; x++) {
      if (x >= in0 && x <= in1) { x = in1; continue; }
      float dx = x - cx;
      blendPx(x, y, c, fminf(fmaxf(r + 0.5f - sqrtf(dx * dx + dy * dy), 0), 1));
    }
  }
}

// Boogband tussen straal r0 en r1, van hoek aFrom tegen de klok in terug naar aTo
// (wiskundige graden: 0 = rechts, 90 = boven; aFrom > aTo), met zachte randen
void aaArcBand(float cx, float cy, float r0, float r1, float aFrom, float aTo, uint16_t c) {
  float span = aFrom - aTo;
  int ya = max((int)floorf(cy - r1 - 1), Y0), yb = min((int)ceilf(cy + r1 + 1), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = cy - y;
    float h1 = (r1 + 1) * (r1 + 1) - dy * dy;
    if (h1 <= 0) continue;
    int xr = (int)sqrtf(h1) + 1;
    float h0 = (r0 - 1) * (r0 - 1) - dy * dy;
    int xi = h0 > 0 ? (int)sqrtf(h0) : 0;
    for (int x = max((int)cx - xr, 0); x <= min((int)cx + xr, W - 1); x++) {
      float dx = x - cx;
      if (xi > 1 && fabsf(dx) < xi - 1) { x = (int)(cx + xi - 2); continue; }
      float dd = dx * dx + dy * dy;
      if (dd < (r0 - 1) * (r0 - 1) || dd > (r1 + 1) * (r1 + 1)) continue;
      float d = sqrtf(dd);
      float rel = fmodf(aFrom - fastAtan2Deg(dy, dx) + 720.0f, 360.0f);
      float de = rel <= span ? fminf(rel, span - rel) : -fminf(rel - span, 360.0f - rel);
      float aA = fminf(fmaxf(de * DEG_TO_RAD * d + 0.5f, 0), 1);
      float aR = fminf(fmaxf(fminf(d - r0, r1 - d) + 0.5f, 0), 1);
      blendPx(x, y, c, aA * aR);
    }
  }
}

static inline uint16_t dim565(uint16_t c, float a) {
  int r = (int)(((c >> 11) & 31) * a + 0.5f), g = (int)(((c >> 5) & 63) * a + 0.5f), b = (int)((c & 31) * a + 0.5f);
  return (uint16_t)((r << 11) | (g << 5) | b);
}

// Toerenboog per pixel: hoek en straal bepalen welk segment, de afstand tot de rand
// bepaalt de dekking. Zo zijn alle segmenten en tussenruimtes even breed, zonder trapjes.
void s2kArcAA(const uint16_t* col) {
  const float stepDeg = S2K_SPAN / S2K_N, stepRad = stepDeg * DEG_TO_RAD;
  const float rMin = S2K_RIN - 1.0f, rMax = S2K_ROUT + S2K_GROW + 1.0f;
  const int yTop = (int)(S2K_CY - rMax) - 1;
  const int yBot = (int)(S2K_CY - rMin * sinf((S2K_A0 - S2K_SPAN) * DEG_TO_RAD)) + 2;
  int ya = max(Y0, max(yTop, 0)), yb = min(Y0 + BAND, min(yBot + 1, H));
  for (int y = ya; y < yb; y++) {
    float dy = S2K_CY - y;
    float h2 = rMax * rMax - dy * dy;
    if (h2 <= 0) continue;
    int xr = (int)sqrtf(h2) + 1;
    float in2 = rMin * rMin - dy * dy;
    int xi = in2 > 0 ? (int)sqrtf(in2) : 0;            // binnen de binnencirkel overslaan
    for (int x = max(S2K_CX - xr, 0); x <= min(S2K_CX + xr, W - 1); x++) {
      if (xi > 1 && x > S2K_CX - xi + 1 && x < S2K_CX + xi - 1) { x = S2K_CX + xi - 2; continue; }
      float dx = x - S2K_CX;
      float rr = dx * dx + dy * dy;
      if (rr < rMin * rMin || rr > rMax * rMax) continue;
      float r = sqrtf(rr);
      float t = (S2K_A0 - fastAtan2Deg(dy, dx)) / stepDeg;
      if (t < -0.5f || t > S2K_N + 0.5f) continue;
      int i = (int)floorf(t);
      if (i < 0 || i >= S2K_N) continue;
      float fr = t - i;
      float da = fminf(fr - 0.2f, 0.8f - fr) * stepRad * r;      // pixels tot de zijkant
      if (da <= -0.5f) continue;
      float ro = S2K_ROUT + (float)i / (S2K_N - 1) * S2K_GROW;
      float dr = fminf(r - S2K_RIN, ro - r);                      // pixels tot binnen- of buitenrand
      if (dr <= -0.5f) continue;
      float a = fminf(fmaxf(da + 0.5f, 0), 1) * fminf(fmaxf(dr + 0.5f, 0), 1);
      if (a < 0.03f) continue;
      putPx(x, y, a > 0.97f ? col[i] : dim565(col[i], a));
    }
  }
}

// Dikke lijn met zachte randen (op zwarte achtergrond), voor de maatstreepjes
void aaLineA(float x0, float y0, float x1, float y1, float hw, uint16_t c, float op) {
  int xa = (int)floorf(fminf(x0, x1) - hw - 1), xb = (int)ceilf(fmaxf(x0, x1) + hw + 1);
  int ya = (int)floorf(fminf(y0, y1) - hw - 1), yb = (int)ceilf(fmaxf(y0, y1) + hw + 1);
  ya = max(ya, Y0); yb = min(yb, Y0 + BAND - 1);
  float vx = x1 - x0, vy = y1 - y0, len2 = fmaxf(vx * vx + vy * vy, 0.01f);
  const float lim = hw + 0.5f, lim2 = lim * lim;
  xa = max(xa, 0); xb = min(xb, W - 1);
  for (int y = ya; y <= yb; y++)
    for (int x = xa; x <= xb; x++) {
      float t = ((x - x0) * vx + (y - y0) * vy) / len2;
      t = fminf(fmaxf(t, 0), 1);
      float px = x0 + t * vx - x, py = y0 + t * vy - y;
      float d2 = px * px + py * py;
      if (d2 >= lim2) continue;                                   // ver buiten de lijn: geen wortel nodig
      float a = lim - sqrtf(d2);
      if (a <= 0.03f) continue;
      blendPx(x, y, c, fminf(a, 1.0f) * op);
    }
}
void aaLine(float x0, float y0, float x1, float y1, float hw, uint16_t c) { aaLineA(x0, y0, x1, y1, hw, c, 1.0f); }

// ===========================================================================
//  7-segmentcijfers met zachte randen (zoals een LCD), schuin zoals bij Honda
// ===========================================================================
static const uint8_t SEG7[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
void seg7Char(char ch, float x, float y, float h, float hw, uint16_t col, bool all) {
  static const float S[7][4] = {{0, 0, 1, 0}, {1, 0, 1, .5f}, {1, .5f, 1, 1}, {0, 1, 1, 1},
                                {0, .5f, 0, 1}, {0, 0, 0, .5f}, {0, .5f, 1, .5f}};
  if (y + h + hw + 2 < Y0 || y - hw - 2 > Y0 + BAND) return;      // niet in deze strook
  float w = h * 0.5f, sk = h * 0.09f;
  uint8_t m = all ? 0x7F : (ch >= '0' && ch <= '9' ? SEG7[ch - '0'] : (ch == '-' ? 0x40 : 0));
  for (int k = 0; k < 7; k++) {
    if (!((m >> k) & 1)) continue;
    float x0 = x + S[k][0] * w + (1 - S[k][1]) * sk, y0 = y + S[k][1] * h;
    float x1 = x + S[k][2] * w + (1 - S[k][3]) * sk, y1 = y + S[k][3] * h;
    float dx = x1 - x0, dy = y1 - y0, len = sqrtf(dx * dx + dy * dy), ins = hw * 1.45f / len;
    aaLine(x0 + dx * ins, y0 + dy * ins, x1 - dx * ins, y1 - dy * ins, hw, col);
  }
}
// Afstand tussen de cijfers (x hoogte). Een cijfer is 0,5 breed + schuinte + lijndikte,
// dus onder ~0,74 raken de cijfers elkaar. De S2000 houdt zijn krappe 0,68.
static __thread float seg7Pitch = 0.80f;
float seg7Adv(char ch, float h) { return ch == '.' ? h * 0.26f : h * seg7Pitch; }
float seg7Width(const char* s, float h) {
  float w = 0; for (const char* p = s; *p; p++) w += seg7Adv(*p, h);
  return w - h * 0.18f;
}
// gecentreerd op (cx, cy); ghost = kleur van de "uit"-segmenten (0 = geen), glow = gloed (0 = geen)
void seg7Draw(const char* s, float cx, float cy, float h, uint16_t col, uint16_t ghost = 0, uint16_t glow = 0) {
  float hw = h * 0.062f + 0.4f;
  float x = cx - seg7Width(s, h) / 2, y = cy - h / 2;
  for (const char* p = s; *p; p++) {
    if (*p == '.') aaDisc(x + h * 0.02f, y + h - hw * 0.3f, hw * 1.15f, col);
    else {
      if (ghost) seg7Char(*p, x, y, h, hw, ghost, true);
      if (glow)  seg7Char(*p, x, y, h, hw * 1.9f, glow, false);   // smallere gloed: loopt niet in het buurcijfer
      seg7Char(*p, x, y, h, hw, col, false);
    }
    x += seg7Adv(*p, h);
  }
}

void seg7DrawR(const char* s, float xr, float cy, float h, uint16_t col, uint16_t ghost = 0) {
  seg7Draw(s, xr - seg7Width(s, h) / 2, cy, h, col, ghost);
}
// kleine rij: label links, waarde rechts (voor pagina's met veel regels)
void drawRowS(int y, const char* name, const String& v, const char* unit, uint16_t col) {
  textAt(name, 8, y, F_9, C_GREY);
  int uw = unit[0] ? unitW(unit, F_9) : 0;
  rightText(v, 312 - uw - (uw ? 5 : 0), y, F_B9, col);
  if (uw) drawUnit(unit, 312 - uw, y, F_9, C_GREY);
  cv.drawFastHLine(8, YY(y + 6), 304, C_DKGREY);
}
void drawBtn(int x, int y, int w, int h, const String& s, uint16_t border, uint16_t txtCol = C_TEXT) {
  cv.fillRoundRect(x, YY(y), w, h, 6, C_PANEL);
  cv.drawRoundRect(x, YY(y), w, h, 6, border);
  fitText(s, x + w / 2, y + h / 2 + 6, F_B9, txtCol, textdatum_t::baseline_center, w - 10);
}


void s2kDrawSeg(int i, uint16_t c) {
  const Seg& s = s2kSeg[i];
  if (s.ymax < Y0 || s.ymin >= Y0 + BAND) return;
  cv.fillTriangle(s.x[0], YY(s.y[0]), s.x[1], YY(s.y[1]), s.x[2], YY(s.y[2]), c);
  cv.fillTriangle(s.x[0], YY(s.y[0]), s.x[2], YY(s.y[2]), s.x[3], YY(s.y[3]), c);
}

// Waarschuwingslampje motorstoring (check engine): vereenvoudigd motorblok
void s2kCel(int cx, int cy, bool on) {
  uint16_t c = on ? C_S2K_ORG : 0x2080;
  cv.drawRect(cx - 10, YY(cy - 6), 20, 13, c);          // motorblok
  cv.drawRect(cx - 9,  YY(cy - 5), 18, 11, c);
  cv.fillRect(cx - 5,  YY(cy - 10), 10, 4, c);          // bovenkant
  cv.fillRect(cx - 15, YY(cy - 2), 5, 5, c);            // links
  cv.fillRect(cx + 10, YY(cy - 3), 4, 3, c);            // rechts
  cv.fillRect(cx + 14, YY(cy - 6), 2, 9, c);
}
// Waarschuwingslampje laadstroom/accu
void s2kBatt(int cx, int cy, bool on) {
  uint16_t c = on ? C_S2K_RED : 0x2800;
  cv.drawRect(cx - 12, YY(cy - 6), 24, 14, c);
  cv.drawRect(cx - 11, YY(cy - 5), 22, 12, c);
  cv.fillRect(cx - 9, YY(cy - 9), 4, 3, c);             // polen
  cv.fillRect(cx + 5, YY(cy - 9), 4, 3, c);
  cv.drawFastHLine(cx - 8, YY(cy), 5, c);               // -
  cv.drawFastHLine(cx + 3, YY(cy), 5, c);               // +
  cv.drawFastVLine(cx + 5, YY(cy - 2), 5, c);
}

// segmentbalk zoals de temperatuur- en tankmeter van de S2000
void s2kBar(int x, int y, int w, float pct, bool valid, const char* lo, const char* hi, int redFrom) {
  const int n = 8, gap = 2, sw = (w - (n - 1) * gap) / n;
  int lit = valid ? constrain((int)roundf(pct / 100.0f * n), 0, n) : 0;
  for (int k = 0; k < n; k++) {
    uint16_t c = k < lit ? (k >= redFrom ? C_S2K_RED : C_S2K_ORG) : C_S2K_OFF;
    cv.fillRect(x + k * (sw + gap), YY(y), sw, 11, c);
  }
  cv.drawFastHLine(x - 2, YY(y + 15), w + 4, C_GREY);
  txt(lo, x - 6, y + 11, F_B9, C_TEXT, textdatum_t::baseline_right);
  txt(hi, x + w + 6, y + 11, F_B9, C_TEXT, textdatum_t::baseline_left);
}

void drawS2k() {
  if (!s2kReady) s2kInit();
  seg7Pitch = 0.68f;                                 // S2000: krappe LCD-cijfers, zoals het was
  cv.fillScreen(C_BLACK);                            // de S2000-klok is zwart

  bool hasRpm = valTime[0x0C], hasSpd = valTime[0x0D];
  float rpm = hasRpm ? rpmShown : 0;                          // vloeiend
  bool blink = shiftNow && (frameMs / 110) % 2 == 0;

  // --- toerenboog
  // vloeiend: het voorste segment licht geleidelijk op, dus geen stapjes
  const float litF = rpm / RPM_MAX * S2K_N;
  const int lit = (int)ceilf(litF);                  // segmenten die (deels) aan zijn
  uint16_t segCol[S2K_N];
  for (int i = 0; i < S2K_N; i++) {
    bool redZone = (i + 0.5f) / S2K_N * RPM_MAX >= RPM_SHIFT;
    uint16_t off = redZone ? 0x3000 : C_S2K_OFF;      // rode zone altijd zichtbaar
    uint16_t on  = blink ? C_S2K_RED : s2kSegColor(i);   // schakellamp: hele boog flitst rood
    float fill = constrain(litF - i, 0.0f, 1.0f);
    segCol[i] = fill >= 1 ? on : (fill <= 0 ? off : mix565(on, off, fill));
  }
  int pk = (int)(peakRpm / RPM_MAX * S2K_N + 0.5f) - 1;            // piekmarkering
  if (pk >= lit && pk < S2K_N && peakRpm > 1500) segCol[pk] = C_WHITE;
  s2kArcAA(segCol);

  // --- maatstreepjes en cijfers (x1000)
  for (int k = 0; k <= (int)(RPM_MAX / 1000); k++) {
    float a = s2kAngle(k * 1000.0f) * DEG_TO_RAD;
    float ca = cosf(a), sa = sinf(a);
    uint16_t tc = (k * 1000 >= RPM_SHIFT) ? C_S2K_RED : C_WHITE;
    aaLine(S2K_CX + 133 * ca, S2K_CY - 133 * sa, S2K_CX + 143 * ca, S2K_CY - 143 * sa, 1.4f, tc);
    String ks(k);
    float rn = numRadius(133, 3, textW(ks, F_B12), AF_B12.capH, a);       // streepjes beginnen op r = 133
    txt(ks, (int)roundf(S2K_CX + rn * ca), (int)roundf(S2K_CY - rn * sa), F_B12, tc, textdatum_t::middle_center);
    if (k < RPM_MAX / 1000) {                          // half-streepje
      float ah = s2kAngle(k * 1000.0f + 500) * DEG_TO_RAD;
      aaLine(S2K_CX + 138 * cosf(ah), S2K_CY - 138 * sinf(ah),
             S2K_CX + 143 * cosf(ah), S2K_CY - 143 * sinf(ah), 0.9f, C_GREY);
    }
  }
  cv.setFont(&fonts::Font0); cv.setTextSize(1);
  cv.setTextDatum(textdatum_t::top_left); cv.setTextColor(C_TEXT);
  cv.drawString("x1000r/min", 56, YY(164));

  // --- snelheid: LCD-cijfers met "uitgeschakelde" 888 erachter
  {
    char sb[5] = "   ";
    if (hasSpd) snprintf(sb, sizeof(sb), "%3d", (int)vals[0x0D]);
    seg7DrawR(sb, 214, 126, 58, C_S2K_RED, C_S2K_GHOST);
  }
  txt("km/h", 220, 164, F_9, C_S2K_RED, textdatum_t::baseline_left);      // iets lager: vrij van de toerenboog

  // --- waarschuwingslampjes: motorstoring (PID 01) en accu/laadstroom (ATRV)
  bool cel, battWarn;
  warnLamps(cel, battWarn);
  s2kCel(34, 180, cel);
  s2kBatt(286, 180, battWarn);

  // --- oranje uitlezing: accu en inlaatlucht
  if (!elmReady) {
    txt(connStatus, 160, 196, F_9, C_S2K_ORG, textdatum_t::baseline_center);
  } else if (coldWarn()) {
    txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 160, 196, F_B12, C_CYAN, textdatum_t::baseline_center);
  } else {
    seg7DrawR(valTime[PSEUDO_VBAT] ? String(vals[PSEUDO_VBAT], 1).c_str() : "--", 140, 188, 20, C_S2K_ORG);
    seg7DrawR(valTime[0x0F] ? String((int)vals[0x0F]).c_str() : "--", 212, 188, 20, C_S2K_ORG);
    txt("V", 143, 197, F_9, C_S2K_ORG, textdatum_t::baseline_left);
    drawUnit("*C", 217, 197, F_9, C_S2K_ORG);
    cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(0xA200);
    cv.drawString(LG("ACCU", "BATT"), 124, YY(201));               // onder de waarden, vrij van "x1000r/min"
    cv.drawString(LG("INLAAT", "INTAKE"), 200, YY(201));
  }

  // --- balken: motortemperatuur (C-H) en gas
  float ct = vals[0x05];
  s2kBar(24, 212, 96, (ct - TEMP_BAR_MIN) * 100.0f / (TEMP_BAR_MAX - TEMP_BAR_MIN), valTime[0x05], "C", "H", 7);
  s2kBar(200, 212, 96, valTime[0x11] ? relThrottle() : 0, valTime[0x11], "0", "%", 8);
  cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(C_GREY);
  cv.drawString(LG("MOTORTEMP", "COOLANT"), 72, YY(231));
  cv.drawString(LG("GAS", "THR"), 248, YY(231));
  // versnelling tussen de balken, in oranje LCD-cijfers
  cv.drawString(LG("VERSN.", "GEAR"), 160, YY(231));
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  seg7Draw(gs, 160, 216, 26, C_S2K_ORG, C_S2K_GHOST);
  seg7Pitch = 0.80f;
}

void drawRow(int y, const char* name, const String& v, const char* unit, uint16_t col) {
  int uw = unitW(unit, F_12);
  rowLabel(name, 6, y, F_12, C_GREY, 314 - uw - (uw ? 6 : 0) - textW(v, F_B12) - 14);
  rightText(v, 314 - uw - (uw ? 6 : 0), y, F_B12, col, true);
  drawUnit(unit, 314 - uw, y, F_12, C_GREY);
  cv.drawFastHLine(6, YY(y + 9), 308, C_DKGREY);
}

void drawList(const Page& pg) {
  drawHeader(pg.title);
  int y = 60;
  for (auto pid : pg.pids) {
    const PidDef* p = findPid(pid);
    uint16_t col = (pid == 0x05 && valTime[pid]) ? tempColor(vals[pid]) : C_TEXT;
    drawRow(y, tr(p->name), fmtVal(pid), p->unit, col);
    y += 31;
  }
  if (pg.pids.empty()) centerText(LG("Niet ondersteund", "Not supported"), 130, F_12, C_GREY);
}

String fmtTime(uint32_t ms) {
  uint32_t s = ms / 1000;
  char b[16];
  if (s >= 3600) sprintf(b, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)((s / 60) % 60), (unsigned)(s % 60));
  else sprintf(b, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
  return String(b);
}

void drawMax() {
  drawHeader(LG("Rit maximaal", "Trip maximum"));
  bool on = elmReady;
  drawRow(62, LG("Snelheid", "Speed"),  on ? String((int)rmax.spd) : "--", "km/h", C_TEXT);
  drawRow(96, LG("Toerental", "Engine speed"), on ? String((int)rmax.rpm) : "--", "rpm", rmax.rpm >= SHIFT_RPM ? C_ORANGE : C_TEXT);
  drawRow(130, LG("Koelvloeistof", "Coolant"), (on && rmax.cool > -90) ? String((int)rmax.cool) : "--", "*C",
          rmax.cool > -90 ? tempColor(rmax.cool) : C_TEXT);
  drawRow(164, LG("Max. gas", "Max. throttle"), on ? String((int)rmax.thr) : "--", "%", C_TEXT);
  drawRow(198, LG("Rittijd", "Trip time"), on ? fmtTime(frameMs > rmax.start ? frameMs - rmax.start : 0) : "--", "", C_TEXT);
  centerText(LG("lang drukken = op nul", "long press = reset"), 232, F_9, C_HINT);
}

void drawDtc() {
  drawHeader(LG("Foutcodes", "Fault codes"));
  if (dtcConfirm) {
    centerText(LG("Alle codes wissen?", "Clear all codes?"), 90, F_B18, C_ORANGE, true);
    centerText(LG("Lang drukken = wissen", "Long press = clear"), 135, F_12, C_TEXT);
    centerText(LG("Tikken = annuleren", "Tap = cancel"), 165, F_12, C_GREY);
    centerText(LG("(motor uit, contact aan)", "(engine off, ignition on)"), 200, F_9, C_HINT);
    return;
  }
  if (!elmReady) {
    centerText(LG("Niet verbonden", "Not connected"), 110, F_B18, C_GREY, true);
    centerText(connStatus, 150, F_9, C_TEXT);
    return;
  }
  textAt(milOn ? LG("Storingslamp AAN", "Engine light ON") : LG("Storingslamp uit", "Engine light off"), 8, 56, F_12, milOn ? C_ORANGE : C_GREY);
  if (dtcMsg.length()) rightText(dtcMsg, 314, 56, F_9, C_CYAN);
  if (dtcValid && dtcCount == 0) {
    centerText(LG("Geen foutcodes", "No fault codes"), 135, F_B18, C_GREEN, true);
  } else {
    for (int i = 0; i < dtcCount && i < 6; i++)
      textAt(dtcs[i], 20 + (i % 2) * 155, 104 + (i / 2) * 40, F_B18, C_TEXT, true);
    if (dtcCount > 6) textAt("+" + String(dtcCount - 6) + LG(" meer", " more"), 20, 214, F_9, C_GREY);
  }
  centerText(LG("lang drukken = wissen", "long press = clear"), 232, F_9, C_HINT);
}

// knoppen op de verbindingspagina (2 rijen van 3)
#define BTN_Y1  166
#define BTN_Y2  202
#define BTN_H   32
#define BTN_W   102
static const int BTN_X[3] = {4, 109, 214};
void drawButton(int x, int y, const String& s, uint16_t col) {
  cv.fillRoundRect(x, YY(y), BTN_W, BTN_H, 7, C_PANEL);
  cv.drawRoundRect(x, YY(y), BTN_W, BTN_H, 7, col);
  fitText(s, x + BTN_W / 2, y + 22, F_B9, C_TEXT, textdatum_t::baseline_center, BTN_W - 10);
}

void drawConn() {
  drawHeader(LG("Verbinding", "Connection"));
  bool up = linkUp();
  textAt(LG(BOARD_S3 ? "OBD:" : "CHX:", "OBD:"), 8, 52, F_9, C_GREY);
  String st = up ? String(elmReady ? LG("verbonden, ECU ok", "connected, ECU ok") : LG("verbonden", "connected")) + (activeLink == 3 ? " (Wi-Fi)" : activeLink == 2 ? " (BLE)" : LG(" (klassiek)", " (classic)"))
                 : String(LG("niet verbonden", "not connected"));
  textAt(st, 58, 52, F_B9, up ? C_GREEN : C_ORANGE);
#if BOARD_S3
  fitText(up ? String(linkName) : String(LG("Zoekt via ", "Searching via ")) + (cfgMode ? MODE_TXT[cfgMode] : "BLE + Wi-Fi"),
          8, 72, F_9, C_TEXT, textdatum_t::baseline_left, 304);
  const int logRows = 8;
#else
  const int logRows = 5;
  textAt((macSet(cfgMac) ? macStr(cfgMac) : String(LG("nog geen dongle", "no adapter yet"))) + "  " + (cfgSsp ? String("SSP") : String("PIN ") + String(cfgPin)) + "  " + tr(MODE_TXT[cfgMode]),
         8, 72, F_9, C_TEXT);
#endif
  textAt(protoName.length() ? protoName : connStatus, 8, 92, F_9, C_TEXT);

  // logboek: de laatste regels
  cv.fillRect(4, YY(100), 312, logRows * 11 + 7, C_BLACK);
  cv.drawRect(4, YY(100), 312, logRows * 11 + 7, C_DKGREY);
  cv.setFont(&fonts::Font0);
  cv.setTextDatum(textdatum_t::top_left);
  cv.setTextColor(C_GREY);
  if (xSemaphoreTake(logMtx, pdMS_TO_TICKS(20)) == pdTRUE) {
    int show = logC < logRows ? logC : logRows;
    for (int k = 0; k < show; k++) {
      String l = logL[(logH - show + k + LOGN) % LOGN];
      if (l.length() > 51) l = l.substring(0, 51);
      cv.drawString(l.c_str(), 8, YY(104 + k * 11));
    }
    xSemaphoreGive(logMtx);
  }

#if !BOARD_S3
  drawButton(BTN_X[0], BTN_Y1, "PIN " + cfgPin, C_HONDA);
  drawButton(BTN_X[1], BTN_Y1, cfgSsp ? LG("SSP aan", "SSP on") : LG("SSP uit", "SSP off"), C_HONDA);
  drawButton(BTN_X[2], BTN_Y1, LG("Wis kopp.", "Unpair"), C_HONDA);
#endif
  drawButton(BTN_X[0], BTN_Y2, "Scan", C_HONDA);
  drawButton(BTN_X[1], BTN_Y2, String(BOARD_S3 ? "Via: " : "") + tr(MODE_TXT[cfgMode]), C_HONDA);
  drawButton(BTN_X[2], BTN_Y2, LG("Draai", "Rotate"), C_HONDA);
}

// ---- sprinttijden: 0-100, 80-120 en 100-200 naast elkaar
void accelColumn(int cx, const char* title, const String& status, uint16_t sc,
                 float shown, bool showTime, uint16_t tc, float best) {
  centerTextAt(title, cx, 56, F_B12, C_TEXT);
  String tt = showTime ? String(shown, 2) : String("-.--");
  int w = (int)seg7Width(tt.c_str(), 28);
  seg7Draw(tt.c_str(), cx - 4 + 2, 88 + 2, 28, C_BLACK);
  seg7Draw(tt.c_str(), cx - 4, 88, 28, tc);
  textAt("s", cx - 4 + w / 2 + 3, 102, F_9, C_GREY);
  centerTextAt(status, cx, 126, F_9, sc, false, 100);
  centerTextAt(best > 0 ? String("Rec. " + String(best, 2)) : String("Rec. --"), cx, 148, F_B9, C_HONDA, false, 100);
}

void drawAccel() {
  drawHeader(LG("Sprinttijden", "Sprint times"));
  cv.drawFastVLine(106, YY(40), 116, C_DKGREY);
  cv.drawFastVLine(213, YY(40), 116, C_DKGREY);
  // 0-100
  String st; uint16_t sc = C_TEXT, tc = C_GREY; float shown = 0; bool show = false;
  switch (accState) {
    case ACC_WAIT:  st = elmReady ? LG("Stilstaan", "Stop first") : "Offline"; sc = C_GREY; break;
    case ACC_READY: st = LG("Klaar: rij!", "Ready: go!"); sc = C_GREEN; break;
    case ACC_RUN:   st = LG("Meten...", "Measuring..."); sc = C_YELLOW; tc = C_WHITE; show = true;
                    shown = frameMs > accStart ? (frameMs - accStart) / 1000.0f : 0; break;
    case ACC_DONE:  st = accNewBest ? LG("Record!", "Record!") : LG("Gemeten", "Measured"); sc = accNewBest ? C_GREEN : C_TEXT;
                    tc = accNewBest ? C_GREEN : C_HONDA; shown = accResult; show = true; break;
  }
  accelColumn(53, "0-100", st, sc, shown, show, tc, accBest);
  // 80-120
  sc = C_TEXT; tc = C_GREY; shown = 0; show = false;
  switch (acc2State) {
    case A2_WAIT:  st = elmReady ? LG("Onder 80", "Below 80") : "Offline"; sc = C_GREY; break;
    case A2_ARMED: st = LG("Klaar: gas!", "Ready: go!"); sc = C_GREEN; break;
    case A2_RUN:   st = LG("Meten...", "Measuring..."); sc = C_YELLOW; tc = C_WHITE; show = true;
                   shown = frameMs > acc2Start ? (frameMs - acc2Start) / 1000.0f : 0; break;
    case A2_DONE:  st = acc2NewBest ? LG("Record!", "Record!") : LG("Gemeten", "Measured"); sc = acc2NewBest ? C_GREEN : C_TEXT;
                   tc = acc2NewBest ? C_GREEN : C_HONDA; shown = acc2Result; show = true; break;
  }
  accelColumn(160, "80-120", st, sc, shown, show, tc, acc2Best);
  // 100-200
  sc = C_TEXT; tc = C_GREY; shown = 0; show = false;
  switch (acc3State) {
    case A3_WAIT:  st = elmReady ? LG("Onder 100", "Below 100") : "Offline"; sc = C_GREY; break;
    case A3_ARMED: st = LG("Klaar: gas!", "Ready: go!"); sc = C_GREEN; break;
    case A3_RUN:   st = LG("Meten...", "Measuring..."); sc = C_YELLOW; tc = C_WHITE; show = true;
                   shown = frameMs > acc3Start ? (frameMs - acc3Start) / 1000.0f : 0; break;
    case A3_DONE:  st = acc3NewBest ? LG("Record!", "Record!") : LG("Gemeten", "Measured"); sc = acc3NewBest ? C_GREEN : C_TEXT;
                   tc = acc3NewBest ? C_GREEN : C_HONDA; shown = acc3Result; show = true; break;
  }
  accelColumn(266, "100-200", st, sc, shown, show, tc, acc3Best);

  // snelheidsbalk 0..220 met streepjes bij 80, 100, 120 en 200
  float spd = fresh(0x0D, 3000) ? vals[0x0D] : 0;
  const float PX = 280.0f / 220.0f;
  cv.fillRect(20, YY(162), 280, 12, C_PANEL);
  cv.fillRect(20, YY(162), constrain((int)(spd * PX), 0, 280), 12, C_HONDA);
  cv.drawRect(20, YY(162), 280, 12, C_DKGREY);
  cv.setFont(&fonts::Font0); cv.setTextSize(1);
  cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(C_GREY);
  for (int v : {80, 100, 120, 200}) {
    int x = 20 + (int)(v * PX);
    cv.drawFastVLine(x, YY(160), 16, C_WHITE);
    aaTextD(&AF_S, String(v).c_str(), x, 178, C_GREY, textdatum_t::top_center);
  }
  centerText(String((int)spd) + " km/h", 206, F_12, C_TEXT, true);
  centerText(LG("lang drukken = records wissen", "long press = clear records"), 232, F_9, C_HINT);
}

// ---- sprint over afstand
void drawDrag() {
  drawHeader(LG("Sprint afstand", "Drag strip"));
  cv.drawFastVLine(106, YY(40), 116, C_DKGREY);
  cv.drawFastVLine(213, YY(40), 116, C_DKGREY);
  static const char* NAMES[3] = {"60 ft", "201 m", "402 m"};
  static const int CX[3] = {53, 160, 266};
  DragState ds = drState;
  for (int i = 0; i < 3; i++) {
    String st; uint16_t sc = C_TEXT, tc = C_GREY; float shown = 0; bool show = false;
    if (drT[i] > 0 && (ds == DR_RUN || ds == DR_DONE)) {             // gehaald
      shown = drT[i]; show = true;
      tc = drNewBest[i] ? C_GREEN : C_HONDA;
      st = String((int)(drV[i] + 0.5f)) + " km/h" + (drNewBest[i] ? "  record!" : "");
      sc = drNewBest[i] ? C_GREEN : C_TEXT;
    } else switch (ds) {
      case DR_WAIT:  st = elmReady ? LG("Stilstaan", "Stop first") : "Offline"; sc = C_GREY; break;
      case DR_READY: st = LG("Klaar: rij!", "Ready: go!"); sc = C_GREEN; break;
      case DR_RUN:   st = LG("Meten...", "Measuring..."); sc = C_YELLOW; tc = C_WHITE; show = true;
                     shown = frameMs > drStart ? (frameMs - drStart) / 1000.0f : 0; break;
      case DR_DONE:  st = "-"; sc = C_GREY; break;
    }
    accelColumn(CX[i], NAMES[i], st, sc, shown, show, tc, drBest[i]);
  }
  // afstandsbalk 0..402 m met streepjes bij 60 ft, 201 m en 402 m
  float d = (ds == DR_RUN || ds == DR_DONE) ? fminf(drDist, DR_DIST[2]) : 0;
  const float PX = 280.0f / DR_DIST[2];
  cv.fillRect(20, YY(162), 280, 12, C_PANEL);
  cv.fillRect(20, YY(162), constrain((int)(d * PX), 0, 280), 12, C_HONDA);
  cv.drawRect(20, YY(162), 280, 12, C_DKGREY);
  cv.setFont(&fonts::Font0); cv.setTextSize(1);
  cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(C_GREY);
  for (int i = 0; i < 3; i++) {
    int x = 20 + (int)(DR_DIST[i] * PX);
    if (x > 299) x = 299;
    cv.drawFastVLine(x, YY(160), 16, C_WHITE);
    aaTextD(&AF_S, NAMES[i], constrain(x, 20, 290), 178, C_GREY, textdatum_t::top_center);
  }
  float spd = fresh(0x0D, 3000) ? vals[0x0D] : 0;
  centerText(String((int)d) + " m   " + String((int)spd) + " km/h", 206, F_12, C_TEXT, true);
  centerText(LG("lang drukken = records wissen", "long press = clear records"), 232, F_9, C_HINT);
}

// ---- virtuele dyno
#define DY_GX 34
#define DY_GY 38
#define DY_GW 248
#define DY_GH 150
static inline float dyX(float rpm) { return DY_GX + (rpm - DY_BIN0) / (RPM_MAX - DY_BIN0) * DY_GW; }
void drawDyno() {
  drawHeader(LG("Virtuele dyno", "Virtual dyno"));
  // schaal: vermogen in pk links, koppel in Nm rechts
  float mxPk = 0, mxNm = 0;
  for (int i = 0; i < DY_NB; i++) {
    mxPk = fmaxf(mxPk, dyKw[i] * 1.36f);
    if (dyHasRef) mxPk = fmaxf(mxPk, dyRef[i] / 10.0f * 1.36f);
    mxNm = fmaxf(mxNm, dyNm[i]);
  }
  float pkTop = fmaxf(60, ceilf(mxPk * 1.1f / 20) * 20), nmTop = fmaxf(100, ceilf(mxNm * 1.1f / 25) * 25);
  cv.fillRect(DY_GX, YY(DY_GY), DY_GW, DY_GH, 0x0841);
  for (int k = 1; k < 4; k++) {
    int y = DY_GY + DY_GH - k * DY_GH / 4;
    for (int x = DY_GX; x < DY_GX + DY_GW; x += 4) cv.drawPixel(x, YY(y), 0x2945);
  }
  cv.setFont(&fonts::Font0); cv.setTextSize(1);
  cv.setTextColor(C_GREY); cv.setTextDatum(textdatum_t::top_center);
  for (int r = 1000; r <= (int)RPM_MAX; r += 1000) {
    int x = (int)dyX(r);
    for (int y = DY_GY; y < DY_GY + DY_GH; y += 4) cv.drawPixel(x, YY(y), 0x2945);
    cv.drawString(String(r / 1000).c_str(), x, YY(DY_GY + DY_GH + 3));
  }
  cv.drawRect(DY_GX, YY(DY_GY), DY_GW, DY_GH, C_DKGREY);
  cv.setTextColor(0xF904); cv.setTextDatum(textdatum_t::middle_right);
  cv.drawString(String((int)pkTop).c_str(), DY_GX - 3, YY(DY_GY + 4));
  cv.drawString(String((int)(pkTop / 2)).c_str(), DY_GX - 3, YY(DY_GY + DY_GH / 2));
  cv.drawString(LG("pk", "PS"), DY_GX - 3, YY(DY_GY + DY_GH - 4));
  cv.setTextColor(C_CYAN); cv.setTextDatum(textdatum_t::middle_left);
  cv.drawString(String((int)nmTop).c_str(), DY_GX + DY_GW + 3, YY(DY_GY + 4));
  cv.drawString(String((int)(nmTop / 2)).c_str(), DY_GX + DY_GW + 3, YY(DY_GY + DY_GH / 2));
  cv.drawString("Nm", DY_GX + DY_GW + 3, YY(DY_GY + DY_GH - 4));
  auto yPk = [&](float pk) { return DY_GY + DY_GH - 2 - pk / pkTop * (DY_GH - 4); };
  auto yNm = [&](float nm) { return DY_GY + DY_GH - 2 - nm / nmTop * (DY_GH - 4); };
  // referentie (grijs), dan koppel (cyaan) en vermogen (rood)
  for (int pass = 0; pass < 3; pass++) {
    float px = -1, py = 0;
    for (int i = 0; i < DY_NB; i++) {
      float v = pass == 0 ? (dyHasRef ? dyRef[i] / 10.0f * 1.36f : 0) : (pass == 1 ? dyNm[i] : dyKw[i] * 1.36f);
      if (v <= 0) { px = -1; continue; }
      float x = dyX(DY_BIN0 + i * DY_BINW), y = pass == 1 ? yNm(v) : yPk(v);
      if (px >= 0) aaLine(px, py, x, y, pass == 2 ? 1.1f : 0.8f, pass == 0 ? 0x6B4D : (pass == 1 ? C_CYAN : 0xF904));
      px = x; py = y;
    }
  }
  // live tijdens het meten: streep op het huidige toerental
  float rpmNow = fresh(0x0C, 1500) ? vals[0x0C] : 0;
  if (dyState == 1 && rpmNow > DY_BIN0) cv.drawFastVLine((int)dyX(rpmNow), YY(DY_GY + 1), DY_GH - 2, C_YELLOW);

  // status
  String l1, l2; uint16_t c1 = C_TEXT;
  if (!elmReady) { l1 = LG("Niet verbonden", "Not connected"); c1 = C_GREY; }
  else if (dyState == 1) { l1 = String(LG("Meten in de ", "Measuring, gear ")) + String(dyGear) + LG("e...  ", "...  ") + String((int)rpmNow) + LG(" tpm", " rpm"); c1 = C_YELLOW;
                           l2 = String((int)dyN) + LG(" metingen, gas vol houden", " samples, keep full throttle"); }
  else if (dyState == 2) {
    l1 = String((int)(dyPeakKw * 1.36f + 0.5f)) + LG(" pk  ", " PS  ") + String((int)dyPeakKwRpm) + "   " +
         String((int)(dyPeakNm + 0.5f)) + " Nm  " + String((int)dyPeakNmRpm) + LG(" (wiel)", " (wheel)");
    c1 = C_GREEN;
    l2 = LG("motor ca. ", "engine approx. ") + String((int)(dyPeakKw * 1.36f / (1 - setLoss / 100) + 0.5f)) + LG(" pk   ", " PS   ") +
         LG("", "gear ") + String(dyGear) + LG("e versn.   lang = als referentie", "   long = save as reference");
  }
  else {
    l1 = dyState == 3 ? String(dyMsg) : String(LG("Klaar: vol gas vanaf 1500-4000 tpm", "Ready: full throttle from 1500-4000 rpm"));
    c1 = dyState == 3 ? C_ORANGE : C_TEXT;
    l2 = LG("liefst in de 3e, doortrekken tot de begrenzer", "preferably 3rd gear, up to the limiter");
  }
  centerText(l1, 213, F_B9, c1);
  centerText(l2, 233, F_9, C_HINT);
}

// ---- ritcomputer
void drawTrip() {
  drawHeader(LG("Ritcomputer", "Trip computer"));
  bool on = elmReady || tripKm > 0;
  uint32_t rideMs = (tripStart && frameMs > tripStart) ? frameMs - tripStart : 0;
  drawRow(58,  LG("Afstand", "Distance"), on ? String(tripKm, tripKm < 100 ? 2 : 1) : String("--"), "km", C_TEXT);
  drawRow(87,  LG("Rijtijd", "Trip time"), on ? fmtTime(rideMs) : String("--"), "", C_TEXT);
  drawRow(116, LG("Rijdend", "Moving"), on ? fmtTime(tripMoveMs) : String("--"), "", C_TEXT);
  float avg = tripMoveMs > 10000 ? tripKm / (tripMoveMs / 3600000.0) : 0;
  drawRow(145, LG("Gem. snelheid", "Avg. speed"), avg > 0 ? String((int)(avg + 0.5f)) : String("--"), "km/h", C_TEXT);
  drawRow(174, LG("Max. snelheid", "Max. speed"), on ? String((int)rmax.spd) : String("--"), "km/h", C_TEXT);
  drawRow(203, LG("Totaal gemeten", "Total measured"), String(totKm + totKmUnsaved, 1), "km", C_GREY);
  centerText(LG("lang drukken = rit op nul", "long press = reset trip"), 232, F_9, C_HINT);
}

// ---- instellingen: 6 regels per groep met - en + knoppen
#define SET_Y0   34
#define SET_RH   27
#define SET_BY   208
// menu: alle groepen als knoppen, 2 naast elkaar
#define SM_Y0   36
#define SM_RH   34
static int menuGroup(int x, int y) {                           // welke groep staat hier? -1 = geen
  int p = (y - SM_Y0) / SM_RH * 2 + (x >= W / 2 ? 1 : 0);
  if (y < SM_Y0 || p >= SET_NGROUPS) return -1;
  for (int g = 0; g < SET_NGROUPS; g++) if (groupPos(g) == p) return g;
  return -1;
}
void drawSetMenu() {
  drawHeader(LG("Instellingen", "Settings"));
  for (int g = 0; g < SET_NGROUPS; g++) {
    int p = groupPos(g);
    drawBtn(p % 2 ? 163 : 4, SM_Y0 + p / 2 * SM_RH, 153, SM_RH - 5, tr(SET_GROUPS[g]), C_HONDA);
  }
}
void drawSettings() {
  if (setGroup < 0) { drawSetMenu(); return; }
  String title = tr(SET_GROUPS[setGroup]);
  if (setGroup == 7) {                                         // banden: laat zien hoeveel de snelheid wordt aangepast
    float pc = (tyreFactor() - 1) * 100;
    title += String(" (") + (pc >= 0 ? "+" : "") + String(pc, 1) + "% km/h)";
  }
  drawHeader(title);
  int idx[6]; int n = groupItems(idx);
  for (int k = 0; k < n; k++) {
    Setting& st = SETTINGS[idx[k]];
    int y = SET_Y0 + k * SET_RH;
        String v = (st.v == &setDimAuto || st.v == &setSweep || st.v == &setBeep) ? String(*st.v > 0.5f ? LG("aan", "on") : LG("uit", "off")) : String(*st.v, (unsigned int)st.dec);
    if (st.v == &setLang) v = setLang > 0.5f ? "Nederlands" : "English";
    if ((st.v == &setSleepMin || st.v == &setWakeSec) && *st.v < 0.5f) v = LG("uit", "off");
    bool noUnit = (st.v == &setSleepMin || st.v == &setWakeSec) && *st.v < 0.5f;
    int uw = (st.unit[0] && !noUnit) ? unitW(st.unit, F_9) + 4 : 0;
    rightText(v, 220 - uw, y + 20, F_B9, C_TEXT, true);
    if (uw) drawUnit(st.unit, 222 - uw + 2, y + 20, F_9, C_GREY);
    rowLabel(tr(st.name), 6, y + 19, F_9, C_GREY, 220 - uw - textW(v, F_B9) - 12);
    for (int bb = 0; bb < 2; bb++) {                          // - en +
      int bx = bb ? 276 : 228;
      cv.fillRoundRect(bx, YY(y + 2), 40, 23, 5, C_PANEL);
      cv.drawRoundRect(bx, YY(y + 2), 40, 23, 5, C_HONDA);
      cv.fillRect(bx + 13, YY(y + 13), 14, 3, C_WHITE);
      if (bb) cv.fillRect(bx + 18, YY(y + 7), 3, 14, C_WHITE);
    }
    cv.drawFastHLine(6, YY(y + SET_RH - 1), 308, C_DKGREY);
  }
  if (setGroup == 3)
    centerText(gearRatio > 0 ? LG("Nu gemeten: ", "Measured now: ") + String(gearRatio, 1) + LG(" - tik een naam", " - tap a name") : String(LG("Rij om te meten, tik dan een naam", "Drive to measure, then tap a name")), 190, F_9, C_HINT);
  // onderbalk: links terug naar het menu, rechts de volgende groep
  drawBtn(4, SET_BY + 1, 100, 28, "Menu", C_HONDA);
  drawBtn(110, SET_BY + 1, 206, 28, String(tr(SET_GROUPS[nextGroup(setGroup)])) + "  >", C_HONDA);
}

// ===========================================================================
//  Dashboard 3: in de stijl van de EK9 Civic Type R
//  Witte klokken, zwarte cijfers, rode wijzers en rode zone.
// ===========================================================================
static constexpr uint16_t C_EK_FACE = 0xEF5D;   // gebroken wit
static constexpr uint16_t C_EK_RED  = 0xE0E4;   // wijzerrood
static constexpr uint16_t C_EK_BODY = 0x0841;   // donkere behuizing
#define EK_CX  108
#define EK_CY  126
#define EK_R   104
float ekAng(float v, float vmax, float a0, float sweep) { return a0 - constrain(v / vmax, 0.0f, 1.0f) * sweep; }

// ---- zachte tekst: bij het opstarten op dubbele grootte getekend en verkleind met middeling
// (AAGlyph staat in cyd_types.h, zodat de Arduino IDE het type kent)
AAGlyph aaMake(const char* str, Font f, int ss, float tsz = 1.0f) {
  AAGlyph g;
  LGFX_Sprite t;
  t.setColorDepth(8);
  t.setFont(f);
  t.setTextSize(tsz);
  int tw = t.textWidth(str) + 4, th = t.fontHeight() + 4;
  if (!t.createSprite(tw, th)) return g;
  t.fillScreen(0);
  t.setTextDatum(textdatum_t::top_left);
  t.setTextColor((uint16_t)0xFFFF);
  t.drawString(str, 2, 2);
  int x0 = tw, y0 = th, x1 = -1, y1 = -1;
  for (int y = 0; y < th; y++)
    for (int x = 0; x < tw; x++)
      if (t.readPixel(x, y)) { x0 = min(x0, x); x1 = max(x1, x); y0 = min(y0, y); y1 = max(y1, y); }
  if (x1 >= 0) {
    g.w = (x1 - x0 + ss) / ss; g.h = (y1 - y0 + ss) / ss;
    g.a = (uint8_t*)malloc(g.w * g.h);
    if (g.a) for (int oy = 0; oy < g.h; oy++)
      for (int ox = 0; ox < g.w; ox++) {
        int cnt = 0;
        for (int j = 0; j < ss; j++)
          for (int i = 0; i < ss; i++) {
            int px = x0 + ox * ss + i, py = y0 + oy * ss + j;
            if (px <= x1 && py <= y1 && t.readPixel(px, py)) cnt++;
          }
        g.a[oy * g.w + ox] = cnt * 255 / (ss * ss);
      }
  }
  t.deleteSprite();
  return g;
}
// Straal voor een cijfer binnen een schaal: het midden zo ver naar binnen dat de rand
// van het cijfer (breedte w, hoogte h) precies "gap" pixels van rIn (binnenkant van de
// streepjes) blijft, in elke richting a (radialen).
float numRadius(float rIn, float gap, float w, float h, float a) {
  return rIn - gap - (fabsf(cosf(a)) * w + fabsf(sinf(a)) * h) * 0.5f;
}
// gecentreerd op (cx, cy)
void aaBlit(const AAGlyph& g, float cx, float cy, uint16_t col) {
  if (!g.a) return;
  int x0 = (int)roundf(cx - g.w / 2.0f), y0 = (int)roundf(cy - g.h / 2.0f);
  int ya = max(y0, Y0), yb = min(y0 + (int)g.h, Y0 + BAND);
  for (int y = ya; y < yb; y++) {
    const uint8_t* row = g.a + (y - y0) * g.w;
    for (int x = 0; x < g.w; x++) if (row[x]) blendPx(x0 + x, y, col, row[x] / 255.0f);
  }
}
static AAGlyph gTach[10], gSpd[7], gDig[10], gC, gH, gKmh, gTemp, gX1000, gVersn, gVolt, gLucht, gGas;
void ekGlyphInit() {
  for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) gTach[k] = aaMake(String(k).c_str(), F_B24, 2);
  for (int i = 0; i < 7; i++) gSpd[i] = aaMake(String(i * 40).c_str(), F_B12, 2);
  for (int i = 0; i < 10; i++) gDig[i] = aaMake(String(i).c_str(), F_B12, 2);
  gVolt = aaMake("VOLT", F_B12, 2);
  gLucht = aaMake(LG("LUCHT", "AIR"), F_B12, 2);
  gGas = aaMake(LG("GAS", "THR"), F_B12, 2);
  gC = aaMake("C", F_B18, 2);
  gH = aaMake("H", F_B18, 2);
  gKmh = aaMake("km/h", F_B12, 2);
  gTemp = aaMake("TEMP", F_B12, 2);
  gX1000 = aaMake("x1000r/min", F_12, 2);
  gVersn = aaMake(LG("VERSN.", "GEAR"), F_B12, 2);
}

static inline uint16_t shade565(uint16_t c, float f) {        // kleur lichter (>1) of donkerder (<1)
  int r = (int)((c >> 11) * f + 0.5f), g = (int)(((c >> 5) & 63) * f + 0.5f), b = (int)((c & 31) * f + 0.5f);
  return (uint16_t)((constrain(r, 0, 31) << 11) | (constrain(g, 0, 63) << 5) | constrain(b, 0, 31));
}

// ---- diepte: slagschaduw, metalen rand, bolle plaat met schaduw van de rand
void ekShadow(float cx, float cy, float r) {
  const float ox = 3, oy = 4, soft = 9;
  float sx = cx + ox, sy = cy + oy, ro = r + soft;
  int ya = max((int)floorf(sy - ro), Y0), yb = min((int)ceilf(sy + ro), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = y - sy;
    if (fabsf(dy) > ro) continue;
    int xe = (int)sqrtf(fmaxf(ro * ro - dy * dy, 0)) + 1;
    for (int x = (int)sx - xe; x <= (int)sx + xe; x++) {
      float dx = x - sx, d = sqrtf(dx * dx + dy * dy);
      if (d < r - 4) { x = (int)(sx + sqrtf(fmaxf((r - 4) * (r - 4) - dy * dy, 0))) ; continue; }
      float a = 1.0f - (d - (r - 4)) / (soft + 4);
      blendPx(x, y, C_BLACK, 0.55f * fminf(fmaxf(a, 0), 1));
    }
  }
}
void ekBezel(float cx, float cy, float r, float wdt, bool flash) {
  int ya = max((int)floorf(cy - r - 1), Y0), yb = min((int)ceilf(cy + r + 1), Y0 + BAND - 1);
  float ri = r - wdt;
  for (int y = ya; y <= yb; y++) {
    float dy = y - cy;
    if (fabsf(dy) > r + 0.5f) continue;
    int xe = (int)sqrtf(fmaxf((r + 1) * (r + 1) - dy * dy, 0)) + 1;
    float hi2 = (ri - 1) * (ri - 1) - dy * dy;
    int xi = hi2 > 0 ? (int)sqrtf(hi2) : 0;
    for (int x = (int)cx - xe; x <= (int)cx + xe; x++) {
      float dx = x - cx;
      if (xi > 1 && fabsf(dx) < xi - 1) { x = (int)(cx + xi - 2); continue; }
      float d = sqrtf(dx * dx + dy * dy);
      float a = fminf(fmaxf(fminf(r + 0.5f - d, d - ri + 0.5f), 0), 1);
      if (a <= 0.03f) continue;
      // metaal: licht van boven, met een smalle glans in het midden van de rand
      float up = 0.5f - 0.5f * (dy / r);                       // 1 = boven, 0 = onder
      float mid = 1.0f - fabsf((d - (ri + wdt / 2)) / (wdt / 2));
      uint16_t c;
      if (flash) c = shade565(C_EK_RED, 0.7f + 0.5f * up);
      else       c = shade565(0x8C71, 0.35f + 1.05f * up * up + 0.25f * fmaxf(mid, 0));
      blendPx(x, y, c, a);
    }
  }
}
// Wijzerplaat met bolle schaduw, schaduw van de rand en glasreflectie in 1 stap.
// Schaduw hangt alleen af van de afstand tot het midden: 1 keer in een tabel van 128
// waarden uitgerekend, daarna per pixel alleen opzoeken (heel snel).
// Stijl van de klokken; elk dashboard zet deze aan het begin van zijn tekenfunctie
static __thread uint16_t ekFaceCol = C_EK_FACE, ekTickCol = 0x18C3, ekNeedleCol = C_EK_RED;
static __thread float    ekGlassAmt = 1.0f;
static __thread bool     ekGlassTop = true;   // true = glas over de wijzer (lichte klokken),
                                              // false = oude, zachte reflectie in de plaat (donkere klokken)
void ekStyle(uint16_t face, uint16_t tick, uint16_t needle, float glass, bool glassOnTop = true) {
  ekFaceCol = face; ekTickCol = tick; ekNeedleCol = needle; ekGlassAmt = glass; ekGlassTop = glassOnTop;
}
void ekFace(float cx, float cy, float r) {
  const int N = 128;
  uint8_t base[N], inner[N];
  uint16_t pal[64];
  for (int i = 0; i < N; i++) {
    float rn = sqrtf((float)i / (N - 1));                        // tabel loopt in d^2: index -> d/r
    float sh = 1.02f - 0.12f * rn * rn;
    float in = fminf(fmaxf((rn * r - (r - 10)) / 10, 0), 1);
    base[i]  = (uint8_t)constrain((int)((sh - 0.55f) / 0.5f * 63 + 0.5f), 0, 63);
    inner[i] = (uint8_t)constrain((int)(0.32f * in * in / 0.5f * 63 * 4 + 0.5f), 0, 255);   // x4 voor precisie
  }
  for (int i = 0; i < 64; i++) pal[i] = shade565(ekFaceCol, 0.55f + i * (0.5f / 63));
  const float r2 = r * r, rIn2 = (r - 1) * (r - 1);
  const float inv = (N - 1) / r2;
  const float hx = cx - 0.28f * r, hy = cy - 0.50f * r, iax = 1.0f / (0.95f * r), iay = 1.0f / (0.62f * r);
  const float gYmax = cy + 0.15f * r;
  int ya = max((int)floorf(cy - r - 1), Y0), yb = min((int)ceilf(cy + r + 1), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = y - cy, dy2 = dy * dy;
    if (fabsf(dy) > r + 0.5f) continue;
    float top = fminf(fmaxf(-dy / r + 0.25f, 0), 1);
    int topQ = (int)((0.35f + 0.65f * top) * 64);                  // 0..64
    int xe = (int)sqrtf(fmaxf((r + 1) * (r + 1) - dy2, 0)) + 1;
    bool glassRow = !ekGlassTop && y <= gYmax;    // lichte klokken: glas komt óver de wijzer (ekGlassOver)
    float ey = (y - hy) * iay, ey2 = ey * ey;
    for (int x = max((int)cx - xe, 0); x <= min((int)cx + xe, W - 1); x++) {
      float dx = x - cx, d2 = dx * dx + dy2;
      if (d2 > (r + 0.5f) * (r + 0.5f)) continue;
      int idx = (int)(d2 * inv); if (idx > N - 1) idx = N - 1;
      int lvl = base[idx] - ((inner[idx] * topQ) >> 8);
      uint16_t c = pal[constrain(lvl, 0, 63)];
      if (glassRow) {                                             // glas: zachte vlek linksboven + randje
        float ex = (x - hx) * iax;
        float e = 1.0f - (ex * ex + ey2);
        float ga = e > 0 ? e * e * 0.22f * ekGlassAmt : 0;
        if (dy < 0 && d2 > (r - 7) * (r - 7)) {
          float band = 1.0f - fabsf(sqrtf(d2) - (r - 4)) / 2.5f;
          if (band > 0) ga += band * 0.28f * ekGlassAmt * fminf(-dy / r * 1.6f, 1.0f);
        }
        if (ga > 0.02f) c = mix565(C_WHITE, c, fminf(ga, 0.5f));
      }
      if (d2 <= rIn2) putPx(x, y, c);
      else blendPx(x, y, c, fminf(r + 0.5f - sqrtf(d2), 1.0f));  // zachte rand
    }
  }
}
// ---- glas: zachte reflectie linksboven en een glanzend randje boven
void ekGlass(float cx, float cy, float r) {
  float hx = cx - 0.28f * r, hy = cy - 0.50f * r, ax = 0.95f * r, ay = 0.62f * r;
  int ya = max((int)floorf(cy - r), Y0), yb = min((int)ceilf(cy + 0.15f * r), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = y - cy;
    int xe = (int)sqrtf(fmaxf(r * r - dy * dy, 0));
    for (int x = max((int)cx - xe, 0); x <= min((int)cx + xe, W - 1); x++) {
      float dx = x - cx, d = sqrtf(dx * dx + dy * dy);
      if (d > r - 1) continue;
      float ex = (x - hx) / ax, ey = (y - hy) / ay;
      float e = 1.0f - (ex * ex + ey * ey);
      float a = e > 0 ? e * e * 0.22f : 0;                      // grote zachte vlek
      float band = 1.0f - fabsf(d - (r - 4)) / 2.5f;             // smal randje langs de bovenkant
      if (band > 0 && dy < 0) a += band * 0.28f * fminf(-dy / r * 1.6f, 1.0f);
      if (a > 0.02f) blendPx(x, y, C_WHITE, fminf(a, 0.5f));
    }
  }
}
// ---- glas over de hele klok, ná de wijzer (zoals in het echt ligt het glas erboven):
//      donkere binnenrand, zachte reflectie linksboven, twee schuine lichtstrepen
//      (weerspiegeling van een raam) en een glimrandje langs de bovenkant.
void ekGlassOver(float cx, float cy, float r) {
  const float amt = ekGlassAmt;
  if (amt <= 0 || !ekGlassTop) return;
  const float r2 = r * r, rimIn = r - 6, rimIn2 = rimIn * rimIn, ir = 1.0f / r;
  const float hx = cx - 0.30f * r, hy = cy - 0.55f * r, iax = 1.0f / (0.85f * r), iay = 1.0f / (0.45f * r);
  const float nx = 0.574f, ny = 0.819f;                     // loodrecht op de lichtstrepen (schuin)
  const float yHi = cy + 0.15f * r;                         // onder deze lijn alleen de donkere rand
  int ya = max((int)floorf(cy - r), Y0), yb = min((int)ceilf(cy + r), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = y - cy, dy2 = dy * dy;
    if (dy2 > r2) continue;
    float xe = sqrtf(r2 - dy2);
    bool upper = y < yHi;
    float ey = (y - hy) * iay, ey2 = ey * ey;
    for (int x = max((int)(cx - xe), 0); x <= min((int)(cx + xe), W - 1); x++) {
      float dx = x - cx, d2 = dx * dx + dy2;
      if (d2 > r2) continue;
      bool rim = d2 > rimIn2;
      if (!upper && !rim) {                                   // midden onder: niets, sla over naar de rand
        int nx2 = (int)(cx + sqrtf(fmaxf(rimIn2 - dy2, 0))) - 1;
        if (nx2 > x) x = nx2;
        continue;
      }
      if (rim) {                                             // schaduw van de rand op het glas
        float d = sqrtf(d2);
        float k = (d - rimIn) / 6.0f;
        blendPx(x, y, C_BLACK, k * k * (dy > 0 ? 0.45f : 0.30f) * amt);
        if (dy < 0) {                                         // glimrandje boven
          float band = 1.0f - fabsf(d - (r - 2.2f)) / 2.0f;
          if (band > 0) blendPx(x, y, C_WHITE, band * 0.40f * fminf(-dy * ir * 1.8f, 1.0f) * amt);
        }
      }
      if (!upper) continue;
      float a = 0;
      float ex = (x - hx) * iax, e = 1.0f - (ex * ex + ey2);  // zachte vlek linksboven
      if (e > 0) a += e * e * 0.16f;
      float sN = (dx * nx + dy * ny) * ir;                    // positie dwars op de strepen
      float fade = fminf(fmaxf(-(dx + dy) * ir * 1.4f, 0), 1);  // alleen linksboven
      if (fade > 0) {
        float s1 = fabsf(sN + 0.40f);
        if (s1 < 0.11f) { float q = 1 - s1 / 0.11f; a += q * q * 0.15f * fade; }
        float s2 = fabsf(sN + 0.20f);
        if (s2 < 0.035f) { float q = 1 - s2 / 0.035f; a += q * 0.12f * fade; }
      }
      a *= amt;
      if (a > 0.02f) blendPx(x, y, C_WHITE, fminf(a, 0.5f));
    }
  }
}

// ---- wijzer met schaduw, en een metalen naaf
// Bewegingsonscherpte: per wijzer onthouden waar hij het vorige beeld stond. Beweegt
// hij snel, dan worden er tussen de oude en nieuwe stand een paar vervagende wijzers
// getekend (zoals het voorste segment van de toerenbalk geleidelijk oplicht). Zo oogt
// de beweging vloeiend, ook als er maar 15-25 beelden per seconde getekend worden.
#define NEEDLE_BLUR      0.65f   // welk deel van de beweging sinds het vorige beeld vervaagt (0 = uit)
#define NEEDLE_BLUR_MAX  7       // maximaal zoveel spookwijzers
struct NeedleMem { float cx, cy, len, angNow, angPrev; uint32_t frame; };
static NeedleMem needleMem[12];
static portMUX_TYPE needleMux = portMUX_INITIALIZER_UNLOCKED;
static float needlePrevAngle(float cx, float cy, float len, float ang) {
  float prev = ang;
  portENTER_CRITICAL(&needleMux);                       // beide cores tekenen dezelfde wijzer
  int slot = -1, freeSlot = -1;
  for (int i = 0; i < 12; i++) {
    NeedleMem& m = needleMem[i];
    if (m.frame && m.cx == cx && m.cy == cy && m.len == len) { slot = i; break; }
    if ((!m.frame || frameMs - m.frame > 1000) && freeSlot < 0) freeSlot = i;   // leeg of al 1 s niet getekend
  }
  if (slot < 0 && freeSlot >= 0) {                      // nieuwe wijzer
    needleMem[freeSlot] = {cx, cy, len, ang, ang, frameMs};
  } else if (slot >= 0) {
    NeedleMem& m = needleMem[slot];
    if (m.frame != frameMs) {                           // eerste strook van een nieuw beeld
      m.angPrev = (frameMs - m.frame < 200) ? m.angNow : ang;   // na een pauze: niet vervagen
      m.angNow = ang; m.frame = frameMs;
    }
    prev = m.angPrev;
  }
  portEXIT_CRITICAL(&needleMux);
  return prev;
}
void ekNeedle(float cx, float cy, float angDeg, float len, float tail, float hw) {
  float a = angDeg * DEG_TO_RAD, ca = cosf(a), sa = sinf(a);
  float x0 = cx - tail * ca, y0 = cy + tail * sa, x1 = cx + len * ca, y1 = cy - len * sa;
  // spookwijzers achter de echte wijzer (alleen bij snelle beweging)
  float d = (angDeg - needlePrevAngle(cx, cy, len, angDeg)) * NEEDLE_BLUR;
  float arcPx = fabsf(d) * DEG_TO_RAD * len;           // zoveel pixels beweegt de punt
  if (arcPx > 1.2f) {
    int n = min(NEEDLE_BLUR_MAX, (int)ceilf(arcPx / 1.5f));
    for (int i = n; i >= 1; i--) {
      float f = (float)i / (n + 1);                     // 1 = ver weg, 0 = bij de wijzer
      float ab = (angDeg - d * f) * DEG_TO_RAD, cb = cosf(ab), sb = sinf(ab);
      float op = 0.55f * (1 - f) * (1 - f) + 0.08f;
      aaLineA(cx - tail * cb, cy + tail * sb, cx + len * cb, cy - len * sb, hw * 0.9f, ekNeedleCol, op);
    }
  }
  aaLineA(x0 + 2, y0 + 3, x1 + 2, y1 + 3, hw + 0.8f, C_BLACK, 0.28f);   // schaduw op de plaat
  aaLine(x0, y0, x1, y1, hw, ekNeedleCol);
  aaLineA(x0 + 0.4f * (x1 - x0) - 0.6f * sa, y0 + 0.4f * (y1 - y0) - 0.6f * ca,
          x1 - 0.6f * sa, y1 - 0.6f * ca, hw * 0.35f, 0xFD34, 0.45f);    // glimlijntje op de wijzer
}
void ekHub(float cx, float cy, float r) {
  aaDisc(cx + 1.5f, cy + 2, r + 1, 0x0000);
  aaDisc(cx, cy, r, 0x2945);
  aaDisc(cx - r * 0.25f, cy - r * 0.3f, r * 0.55f, 0x6B6D);      // glans
  aaDisc(cx, cy, r * 0.35f, ekNeedleCol);
}
void ekTicks(float cx, float cy, float r, float vmax, float step, int majorEvery, float a0, float sweep,
             float lenMajor, float lenMinor) {
  int n = (int)(vmax / step + 0.5f);
  for (int k = 0; k <= n; k++) {
    bool major = (k % majorEvery) == 0;
    float a = ekAng(k * step, vmax, a0, sweep) * DEG_TO_RAD, ca = cosf(a), sa = sinf(a);
    float r0 = r - (major ? lenMajor : lenMinor);
    aaLine(cx + r0 * ca, cy - r0 * sa, cx + r * ca, cy - r * sa, major ? 1.2f : 0.6f, ekTickCol);
  }
}
void ekDial(float cx, float cy, float r, bool flash) {
  ekShadow(cx, cy, r);
  ekBezel(cx, cy, r, 5, flash);
  ekFace(cx, cy, r - 5);
}
void warnLamps(bool& cel, bool& batt) {
  if (sweepActive) { cel = batt = true; return; }           // lampjestest bij het opstarten
  cel = elmReady && milOn;
  batt = false;
  if (elmReady && fresh(PSEUDO_VBAT, 5000)) {
    float v = vals[PSEUDO_VBAT];
    bool running = fresh(0x0C, 3000) && vals[0x0C] > 400;
    batt = running ? (v < setBattLow || v > setBattHigh) : (v < 11.8f);
  }
}

static uint32_t rfKey = 0;                               // vaste laag, zie drawLayered(): 0 = niet gebruiken
static inline bool dashBlink() { return rfKey ? (rfKey & 1) : (shiftNow && (frameMs / 110) % 2 == 0); }
void drawEk9() {
  ekStyle(C_EK_FACE, 0x18C3, C_EK_RED, 1.0f);
  STAT cv.fillScreen(C_EK_BODY);
  bool hasRpm = valTime[0x0C], hasSpd = valTime[0x0D];
  float rpm = hasRpm ? rpmShown : 0;                          // vloeiend
  float spd = hasSpd ? spdShown : 0;
  bool blink = dashBlink();
  const uint16_t INK = 0x18C3;                                   // bijna zwart, iets zachter dan puur zwart

  // --- toerenteller (groot, links)
  STAT ekDial(EK_CX, EK_CY, EK_R, blink);
  const float RF = EK_R - 5;                                     // straal van de plaat
  STAT aaArcBand(EK_CX, EK_CY, RF - 13, RF - 3, ekAng(RPM_SHIFT, RPM_MAX, 225, 270), ekAng(RPM_MAX, RPM_MAX, 225, 270), C_EK_RED);
  STAT ekTicks(EK_CX, EK_CY, RF - 3, RPM_MAX, 500, 2, 225, 270, 13, 7);
  STAT for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) {
    float a = ekAng(k * 1000.0f, RPM_MAX, 225, 270) * DEG_TO_RAD;
    aaBlit(gTach[k], EK_CX + 68 * cosf(a), EK_CY - 68 * sinf(a), k * 1000 >= RPM_SHIFT ? C_EK_RED : INK);
  }
  STAT aaBlit(gX1000, EK_CX, EK_CY - 38, 0x4208);
  // LCD-venster met versnelling, iets verzonken
  STAT cv.fillRoundRect(EK_CX - 25, YY(EK_CY + 29), 50, 32, 5, 0x9CD3);
  STAT cv.fillRoundRect(EK_CX - 24, YY(EK_CY + 30), 48, 30, 4, 0x18C3);
  STAT cv.drawFastHLine(EK_CX - 21, YY(EK_CY + 31), 42, 0x0841);
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  DYN seg7Draw(gs, EK_CX, EK_CY + 45, 22, C_S2K_ORG, 0x3100);
  STAT aaBlit(gVersn, EK_CX, EK_CY + 70, 0x632C);
  DYN ekNeedle(EK_CX, EK_CY, ekAng(rpm, RPM_MAX, 225, 270), RF - 9, 16, 1.7f);
  DYN ekHub(EK_CX, EK_CY, 9);
  DYN ekGlassOver(EK_CX, EK_CY, RF);

  // --- snelheidsmeter (rechtsboven)
  const float SX = 268, SY = 74, SR = 46, SF = SR - 4;
  STAT ekDial(SX, SY, SR, false);
  STAT ekTicks(SX, SY, SF - 2, 180, 20, 2, 225, 270, 7, 4);
  STAT for (int i = 0; i < 5; i++) {
    float a = ekAng(i * 40, 180, 225, 270) * DEG_TO_RAD;
    aaBlit(gSpd[i], SX + (SF - 16) * cosf(a), SY - (SF - 16) * sinf(a), INK);
  }
  STAT aaBlit(gKmh, SX, SY + 21, 0x4208);
  DYN ekNeedle(SX, SY, ekAng(spd, 180, 225, 270), SF - 6, 8, 1.2f);
  DYN ekHub(SX, SY, 5);
  DYN ekGlassOver(SX, SY, SR - 5);

  // --- temperatuurmeter (rechtsonder): C..H over een kwart cirkel
  const float TX = 268, TY = 192, TR = 36, TF = TR - 4;
  STAT ekDial(TX, TY, TR, false);
  STAT aaArcBand(TX, TY, TF - 10, TF - 3, ekAng(setHotTemp - 40, 80, 135, 90), 45, C_EK_RED);
  STAT ekTicks(TX, TY, TF - 3, 80, 20, 2, 135, 90, 7, 4);
  STAT aaBlit(gC, TX + (TF - 13) * cosf(135 * DEG_TO_RAD), TY - (TF - 13) * sinf(135 * DEG_TO_RAD) + 5, INK);
  STAT aaBlit(gH, TX + (TF - 13) * cosf(45 * DEG_TO_RAD), TY - (TF - 13) * sinf(45 * DEG_TO_RAD) + 5, C_EK_RED);
  STAT aaBlit(gTemp, TX, TY + 13, 0x4208);
  float ct = valTime[0x05] ? tmpShown : 40;
  DYN ekNeedle(TX, TY, ekAng(ct - 40, 80, 135, 90), TF - 6, 5, 1.1f);
  DYN ekHub(TX, TY, 4);
  DYN ekGlassOver(TX, TY, TR - 5);

  // --- waarschuwingslampjes in de hoeken + status
  bool cel, batt; warnLamps(cel, batt);
  DYN s2kCel(22, 226, cel);
  DYN s2kBatt(198, 228, batt);
  if (!(layer & 2)) {}
  else if (!elmReady) txt(connStatus, 4, 12, F_9, C_S2K_ORG, textdatum_t::baseline_left);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 4, 12, F_B9, C_CYAN, textdatum_t::baseline_left);
}

// ===========================================================================
//  Dashboard 4: Civic FD2 "two-tier" (2006-2011)
//  Boven: grote digitale snelheid met blauwe gloed. Onder: toerenteller met
//  oplichtende blauwe ring.
// ===========================================================================
static constexpr uint16_t C_FD_BLUE = 0x04FF;
static constexpr uint16_t C_FD_ICE  = 0xCF7F;
void fdBars(int x, int yBase, float pct, bool valid, int redFrom) {
  const int n = 8;
  int lit = valid ? constrain((int)roundf(pct / 100.0f * n), 0, n) : 0;
  for (int k = 0; k < n; k++) {
    int h = 10 + k * 4;
    uint16_t c = k < lit ? (k >= redFrom ? C_RED : C_FD_BLUE) : 0x0886;
    cv.fillRoundRect(x + k * 7, YY(yBase - h), 5, h, 1, c);
  }
}
void drawFd2() {
  STAT cv.fillScreen(C_BLACK);
  bool blink = dashBlink();
  float rpm = valTime[0x0C] ? rpmShown : 0;

  // ---- bovenste laag: digitale snelheid
  STAT cv.fillRoundRect(6, YY(4), 308, 80, 10, 0x0002);
  STAT cv.drawRoundRect(6, YY(4), 308, 80, 10, 0x0110);
  if (!(layer & 2)) {}
  else if (elmReady && valTime[0x0D]) {
    char sb[5]; snprintf(sb, sizeof(sb), "%3d", (int)vals[0x0D]);
    seg7Draw(sb, 148, 44, 54, C_FD_ICE, 0x0004, 0x0110);
  } else {
    seg7Draw("   ", 148, 44, 54, 0, 0x0004);
    txt(connStatus, 160, 50, F_B9, C_FD_BLUE, textdatum_t::baseline_center);
  }
  STAT cv.setFont(&fonts::Font0); STAT cv.setTextSize(1);
  STAT cv.setTextDatum(textdatum_t::top_left); STAT cv.setTextColor(C_FD_BLUE);
  STAT cv.drawString("km/h", 221, YY(66));                   // klein, tussen de cijfers en de gasbalkjes
  // links temperatuur, rechts gas, als oplopende balkjes
  float ct = valTime[0x05] ? tmpShown : 40;
  DYN fdBars(18, 72, (ct - TEMP_BAR_MIN) * 100.0f / (TEMP_BAR_MAX - TEMP_BAR_MIN), valTime[0x05], 7);
  DYN fdBars(248, 72, valTime[0x11] ? relThrottle() : 0, valTime[0x11], 8);
  STAT cv.setFont(&fonts::Font0); STAT cv.setTextDatum(textdatum_t::top_center); STAT cv.setTextColor(0x0319);
  STAT cv.drawString("TEMP", 44, YY(10)); STAT cv.drawString(LG("GAS", "THR"), 274, YY(10));
  // gloeiende lijn tussen de lagen
  STAT for (int i = 0; i < 4; i++) cv.drawFastHLine(20 + i * 6, YY(88 + (i & 1)), 280 - i * 12, i < 2 ? 0x0010 : 0x0219);
  STAT cv.drawFastHLine(40, YY(88), 240, C_FD_BLUE);

  // ---- onderste laag: toerenteller
  const float kCx = 160, kCy = 236, kA0 = 170, kSw = 160;
  uint16_t ring = blink ? C_RED : C_FD_BLUE;
  STAT aaArcBand(kCx, kCy, 127, 143, kA0 + 2, kA0 - kSw - 2, blink ? 0x3000 : 0x0008);   // gloed
  STAT aaArcBand(kCx, kCy, 132, 138, kA0, kA0 - kSw, ring);
  STAT aaArcBand(kCx, kCy, 118, 127, ekAng(RPM_SHIFT, RPM_MAX, kA0, kSw), kA0 - kSw, C_EK_RED);
  ekStyle(C_BLACK, 0xE73C, C_EK_RED, 0);
  STAT ekTicks(kCx, kCy, 128, RPM_MAX, 500, 2, kA0, kSw, 10, 5);
  STAT for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) {
    float a = ekAng(k * 1000.0f, RPM_MAX, kA0, kSw) * DEG_TO_RAD;
    aaBlit(gTach[k], kCx + 106 * cosf(a), kCy - 106 * sinf(a), k * 1000 >= RPM_SHIFT ? C_EK_RED : 0xE73C);
  }
  if (!(layer & 2)) {}
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 160, 176, F_B9, C_CYAN, textdatum_t::baseline_center);
  else aaBlit(gX1000, kCx, 170, 0x9CF3);
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  DYN seg7Draw(gs, kCx, 200, 24, C_FD_ICE, 0x0004, 0x0110);
  DYN ekNeedle(kCx, kCy, ekAng(rpm, RPM_MAX, kA0, kSw), 126, 0, 1.6f);
  DYN ekHub(kCx, kCy, 12);

  bool cel, batt; warnLamps(cel, batt);
  DYN s2kCel(24, 112, cel);
  DYN s2kBatt(296, 114, batt);
}

// ===========================================================================
//  Dashboard 5: Civic EJ9 (1996-2000), zoals jouw eigen klok:
//  zwarte klokken, witte cijfers, oranje wijzers.
// ===========================================================================
void drawEj9() {
  const uint16_t kFace = 0x10A2, kInk = 0xE71C, kNeedle = 0xFB20;
  ekStyle(kFace, kInk, kNeedle, 0.7f, false);          // donkere klok: oude glasreflectie
  STAT cv.fillScreen(C_EK_BODY);
  bool blink = dashBlink();
  float rpm = valTime[0x0C] ? rpmShown : 0, spd = valTime[0x0D] ? spdShown : 0;

  // toerenteller links
  const float kTx = 80, kTy = 110, kTr = 74, kTf = kTr - 5;
  STAT ekDial(kTx, kTy, kTr, blink);
  STAT aaArcBand(kTx, kTy, kTf - 11, kTf - 3, ekAng(RPM_SHIFT, RPM_MAX, 225, 270), ekAng(RPM_MAX, RPM_MAX, 225, 270), C_EK_RED);
  STAT ekTicks(kTx, kTy, kTf - 3, RPM_MAX, 500, 2, 225, 270, 10, 5);
  STAT for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) {
    float a = ekAng(k * 1000.0f, RPM_MAX, 225, 270) * DEG_TO_RAD;
    float rn = numRadius(kTf - 13, 3, gTach[k].w, gTach[k].h, a);        // streepjes beginnen op kTf - 13
    aaBlit(gTach[k], kTx + rn * cosf(a), kTy - rn * sinf(a), k * 1000 >= RPM_SHIFT ? C_EK_RED : kInk);
  }
  STAT aaBlit(gX1000, kTx, kTy + 46, 0x9CF3);                 // onder de cijfers 0 en 8
  DYN ekNeedle(kTx, kTy, ekAng(rpm, RPM_MAX, 225, 270), kTf - 8, 12, 1.5f);
  DYN ekHub(kTx, kTy, 7);
  DYN ekGlassOver(kTx, kTy, kTf);

  // snelheidsmeter rechts (0-200)
  const float kSx = 240, kSy = 110, kSr = 74, kSf = kSr - 5;
  STAT ekDial(kSx, kSy, kSr, false);
  STAT ekTicks(kSx, kSy, kSf - 3, 200, 10, 2, 225, 270, 10, 5);
  STAT for (int i = 0; i < 6; i++) {
    float a = ekAng(i * 40, 200, 225, 270) * DEG_TO_RAD;
    aaBlit(gSpd[i], kSx + 47 * cosf(a), kSy - 47 * sinf(a), kInk);
  }
  STAT aaBlit(gKmh, kSx, kSy + 26, 0x9CF3);
  // LCD (zoals de kilometerteller) met de versnelling
  STAT cv.fillRoundRect(kSx - 20, YY(kSy + 36), 40, 22, 4, 0x18C3);
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  DYN seg7Draw(gs, kSx, kSy + 47, 15, C_S2K_ORG, 0x3100);
  DYN ekNeedle(kSx, kSy, ekAng(spd, 200, 225, 270), kSf - 8, 12, 1.5f);
  DYN ekHub(kSx, kSy, 7);
  DYN ekGlassOver(kSx, kSy, kSf);

  // temperatuurmeter onder in het midden
  const float kMx = 160, kMy = 200, kMr = 34, kMf = kMr - 4;
  STAT ekDial(kMx, kMy, kMr, false);
  STAT aaArcBand(kMx, kMy, kMf - 10, kMf - 3, ekAng(setHotTemp - 40, 80, 135, 90), 45, C_EK_RED);
  STAT ekTicks(kMx, kMy, kMf - 3, 80, 20, 2, 135, 90, 7, 4);
  STAT aaBlit(gC, kMx + (kMf - 13) * cosf(135 * DEG_TO_RAD), kMy - (kMf - 13) * sinf(135 * DEG_TO_RAD) + 5, kInk);
  STAT aaBlit(gH, kMx + (kMf - 13) * cosf(45 * DEG_TO_RAD), kMy - (kMf - 13) * sinf(45 * DEG_TO_RAD) + 5, C_EK_RED);
  STAT aaBlit(gTemp, kMx, kMy + 13, 0x9CF3);
  float ct = valTime[0x05] ? tmpShown : 40;
  DYN ekNeedle(kMx, kMy, ekAng(ct - 40, 80, 135, 90), kMf - 6, 5, 1.1f);
  DYN ekHub(kMx, kMy, 4);
  DYN ekGlassOver(kMx, kMy, kMr - 5);

  bool cel, batt; warnLamps(cel, batt);
  DYN s2kCel(22, 224, cel);
  DYN s2kBatt(298, 226, batt);
  if (!(layer & 2)) {}
  else if (!elmReady) txt(connStatus, 160, 14, F_9, C_S2K_ORG, textdatum_t::baseline_center);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 160, 14, F_B9, C_CYAN, textdatum_t::baseline_center);
}

// ===========================================================================
//  Dashboard 6: NSX (NA1)
//  Grote toerenteller met digitale snelheid erin, rechts vier kleine meters.
// ===========================================================================
void nsxMini(float cx, float cy, const AAGlyph& label, float v, float vmin, float vmax, bool valid,
             float redLo, float redHi) {
  const float kR = 25, kRf = kR - 4, kA0 = 200, kSw = 220;
  STAT ekDial(cx, cy, kR, false);
  if ((layer & 1) && redHi > redLo) aaArcBand(cx, cy, kRf - 6, kRf - 2, ekAng(redLo - vmin, vmax - vmin, kA0, kSw),
                               ekAng(redHi - vmin, vmax - vmin, kA0, kSw), C_EK_RED);
  STAT ekTicks(cx, cy, kRf - 2, vmax - vmin, (vmax - vmin) / 4, 2, kA0, kSw, 6, 3);
  STAT aaBlit(label, cx, cy + 11, 0x9CF3);
  if ((layer & 2) && valid) ekNeedle(cx, cy, ekAng(v - vmin, vmax - vmin, kA0, kSw), kRf - 3, 3, 1.0f);
  DYN ekHub(cx, cy, 3);
  DYN ekGlassOver(cx, cy, kR - 5);
}
void drawNsx() {
  ekStyle(0x0841, 0xEF7D, 0xFA60, 0.9f, false);       // donkere klok: oude glasreflectie
  STAT cv.fillScreen(C_EK_BODY);
  bool blink = dashBlink();
  float rpm = valTime[0x0C] ? rpmShown : 0;
  const float kCx = 124, kCy = 122, kR = 108, kRf = kR - 5;

  STAT ekDial(kCx, kCy, kR, blink);
  STAT aaArcBand(kCx, kCy, kRf - 14, kRf - 3, ekAng(RPM_SHIFT, RPM_MAX, 225, 270), ekAng(RPM_MAX, RPM_MAX, 225, 270), C_EK_RED);
  STAT ekTicks(kCx, kCy, kRf - 3, RPM_MAX, 250, 4, 225, 270, 13, 6);
  STAT for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) {
    float a = ekAng(k * 1000.0f, RPM_MAX, 225, 270) * DEG_TO_RAD;
    aaBlit(gTach[k], kCx + 76 * cosf(a), kCy - 76 * sinf(a), k * 1000 >= RPM_SHIFT ? C_EK_RED : 0xEF7D);
  }
  STAT aaBlit(gX1000, kCx, kCy - 40, 0x9CF3);
  // digitale snelheid in de klok (amber LCD)
  STAT cv.fillRoundRect(kCx - 42, YY(kCy + 26), 84, 38, 6, 0x2104);
  STAT cv.fillRoundRect(kCx - 40, YY(kCy + 28), 80, 34, 5, 0x0841);
  char sb[5] = "   ";
  if (elmReady && valTime[0x0D]) snprintf(sb, sizeof(sb), "%3d", (int)vals[0x0D]);
  DYN seg7Draw(sb, kCx - 4, kCy + 45, 26, C_S2K_ORG, 0x2900);
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  DYN seg7Draw(gs, kCx, kCy + 76, 13, C_S2K_ORG, 0x2900);
  STAT aaBlit(gKmh, kCx + 27, kCy + 76, 0x9CF3);                 // naast de versnelling, vrij van de 8
  DYN ekNeedle(kCx, kCy, ekAng(rpm, RPM_MAX, 225, 270), kRf - 10, 16, 1.7f);
  DYN ekHub(kCx, kCy, 9);
  DYN ekGlassOver(kCx, kCy, kRf);

  // vier kleine meters rechts
  float ct = valTime[0x05] ? tmpShown : 40;
  float vb = valTime[PSEUDO_VBAT] ? vals[PSEUDO_VBAT] : 0;
  float ia = valTime[0x0F] ? vals[0x0F] : 0;
  float th = valTime[0x11] ? relThrottle() : 0;
  nsxMini(284, 31,  gTemp,  ct, 40, 130, valTime[0x05], setHotTemp, 130);
  nsxMini(284, 88,  gVolt,  vb, 10, 16,  valTime[PSEUDO_VBAT], 10, 11.8f);
  nsxMini(284, 145, gLucht, ia, -10, 70, valTime[0x0F], 0, 0);
  nsxMini(284, 202, gGas,   th, 0, 100,  valTime[0x11], 0, 0);

  bool cel, batt; warnLamps(cel, batt);
  DYN s2kCel(22, 224, cel);
  DYN s2kBatt(234, 228, batt);
  if (!(layer & 2)) {}
  else if (!elmReady) txt(connStatus, 4, 12, F_9, C_S2K_ORG, textdatum_t::baseline_left);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 4, 12, F_B9, C_CYAN, textdatum_t::baseline_left);
}

// ===========================================================================
//  Dashboard 7: HR-V 2021, moderne TFT-stijl
//  Dunne oplichtende toerenring, grote witte snelheid, info-tegels.
// ===========================================================================
void hrvRing(float cx, float cy, float r0, float r1, float a0, float sweep, float frac, bool blink) {
  float fillDeg = constrain(frac, 0.0f, 1.0f) * sweep;
  float redDeg = RPM_SHIFT / RPM_MAX * sweep;
  int ya = max((int)floorf(cy - r1 - 1), Y0), yb = min((int)ceilf(cy + r1 + 1), Y0 + BAND - 1);
  for (int y = ya; y <= yb; y++) {
    float dy = cy - y;
    float h1 = (r1 + 1) * (r1 + 1) - dy * dy;
    if (h1 <= 0) continue;
    int xr = (int)sqrtf(h1) + 1;
    float h0 = (r0 - 1) * (r0 - 1) - dy * dy;
    int xi = h0 > 0 ? (int)sqrtf(h0) : 0;
    for (int x = max((int)cx - xr, 0); x <= min((int)cx + xr, W - 1); x++) {
      float dx = x - cx;
      if (xi > 1 && fabsf(dx) < xi - 1) { x = (int)(cx + xi - 2); continue; }
      float d = sqrtf(dx * dx + dy * dy);
      float aR = fminf(fmaxf(fminf(d - r0, r1 - d) + 0.5f, 0), 1);
      if (aR <= 0.03f) continue;
      float rel = fmodf(a0 - fastAtan2Deg(dy, dx) + 720.0f, 360.0f);
      float pxd = d * DEG_TO_RAD;
      float relS = rel > sweep ? rel - 360.0f : rel;               // net voor het begin: negatief
      float aE = fminf(fmaxf(fminf(relS, sweep - relS) * pxd + 0.5f, 0), 1);
      if (aE <= 0.03f) continue;
      float f = fminf(fmaxf((fillDeg - relS) * pxd + 0.5f, 0), 1);  // 1 = gevuld
      uint16_t fc;
      if (blink) fc = C_RED;
      else if (relS >= redDeg) fc = 0xF8E4;
      else fc = mix565(0x5E3F, C_WHITE, relS / sweep);             // wit -> lichtblauw
      uint16_t c = f >= 0.99f ? fc : mix565(fc, 0x2124, f);
      blendPx(x, y, c, aR * aE);
    }
  }
}
void hrvCard(int x, int y, int w, int h, const char* label, const String& val, const char* unit, uint16_t col) {
  cv.fillRoundRect(x, YY(y), w, h, 7, 0x0884);
  cv.drawRoundRect(x, YY(y), w, h, 7, 0x2129);
  cv.setFont(&fonts::Font0); cv.setTextSize(1); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(0x8C71);
  cv.drawString(label, x + w / 2, YY(y + 7));
  txt(val, x + w / 2, y + h - 12, F_B12, col, textdatum_t::baseline_center);
  if (unit[0]) {
    cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(0x8C71);
    cv.drawString(unit, x + w / 2, YY(y + h - 10));
  }
}
void drawHrv() {
  // achtergrond: donkerblauw naar zwart
  // Donkerblauw naar zwart, met een zachte lichte gloed in het midden achter de klok.
  // RGB565 heeft maar 32 blauwtinten; ordered dithering (4x4) maakt de overgang vloeiend.
  static const uint8_t BAYER[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  STAT for (int r = 0; r < BAND && Y0 + r < H; r++) {
    int y = Y0 + r;
    float fy = (float)y / (H - 1);
    float bRow = 11.0f * (1 - fy) * (1 - fy) + 0.6f;          // blauw (0-31)
    float gRow = 4.2f * (1 - fy) * (1 - fy);                    // groen (0-63)
    float dy = (y - 118) / 120.0f;
    const uint8_t* by = BAYER[y & 3];
    static float dx2[W];                                        // eenmalig: (x-afstand tot midden)^2
    if (dx2[0] == 0) for (int x = 0; x < W; x++) { float d = (x - 160) / 170.0f; dx2[x] = d * d; }
    for (int x = 0; x < W; x++) {
      float glow = fmaxf(0, 1 - (dx2[x] + dy * dy));            // licht midden
      float bv = bRow + glow * 3.0f, gv = gRow + glow * 2.0f;
      float th = (by[x & 3] + 0.5f) / 16.0f;
      int b = (int)bv + ((bv - (int)bv) > th ? 1 : 0);
      int g = (int)gv + ((gv - (int)gv) > th ? 1 : 0);
      putPx(x, y, (uint16_t)((g << 5) | b));
    }
  }
  bool blink = dashBlink();
  float rpm = valTime[0x0C] ? rpmShown : 0;
  const float kCx = 160, kCy = 118, kA0 = 225, kSw = 270;

  // toerenring
  STAT aaArcBand(kCx, kCy, 106, 108, ekAng(RPM_SHIFT, RPM_MAX, kA0, kSw), kA0 - kSw, 0xC000);
  STAT for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) {
    float a = ekAng(k * 1000.0f, RPM_MAX, kA0, kSw) * DEG_TO_RAD;
    bool red = k * 1000 >= RPM_SHIFT;
    aaDisc(kCx + 89 * cosf(a), kCy - 89 * sinf(a), 1.6f, red ? 0xC000 : 0x6B6D);
    aaBlit(gDig[k], kCx + 78 * cosf(a), kCy - 78 * sinf(a), red ? 0xE8E4 : 0x9CF3);
  }
  if (!(layer & 2)) return;                                         // de rest is beweeglijk
  hrvRing(kCx, kCy, 96, 104, kA0, kSw, rpm / RPM_MAX, blink);
  if (rpm > 50) {                                                   // gloeiend eindpunt
    float a = ekAng(rpm, RPM_MAX, kA0, kSw) * DEG_TO_RAD;
    float ex = kCx + 100 * cosf(a), ey = kCy - 100 * sinf(a);
    aaDisc(ex, ey, 7, 0x0211);
    aaDisc(ex, ey, 4, blink ? C_RED : C_WHITE);
  }
  // snelheid in het midden
  {                                                        // grote zachte cijfers
    String sv = (elmReady && valTime[0x0D]) ? String((int)vals[0x0D]) : String("--");
    aaTextD(&AF_HUGE, sv.c_str(), (int)kCx, (int)kCy - 4, C_WHITE, textdatum_t::middle_center);
  }
  txt("km/h", kCx, kCy + 34, F_9, 0x8C71, textdatum_t::baseline_center);
  int g = elmReady ? currentGear() : 0;
  cv.fillRoundRect(kCx - 17, YY(kCy + 44), 34, 30, 6, 0x0884);
  cv.drawRoundRect(kCx - 17, YY(kCy + 44), 34, 30, 6, 0x041F);
  txt(g > 0 ? String(g) : String("-"), kCx, kCy + 67, F_B12, C_WHITE, textdatum_t::baseline_center);

  // links: temperatuurbalk
  float ct = valTime[0x05] ? tmpShown : 40;
  float tp = constrain((ct - TEMP_BAR_MIN) / (TEMP_BAR_MAX - TEMP_BAR_MIN), 0.0f, 1.0f);
  cv.fillRoundRect(14, YY(48), 14, 150, 7, 0x0884);
  int th = (int)(tp * 146);
  if (valTime[0x05] && th > 0)
    cv.fillRoundRect(16, YY(196 - th), 10, th, 5, ct >= setHotTemp ? C_RED : (ct < 60 ? 0x5E3F : C_WHITE));
  aaBlit(gH, 21, 38, ct >= setHotTemp ? C_RED : 0x9CF3);
  aaBlit(gC, 21, 208, 0x9CF3);
  if (valTime[0x05]) {
    String v = String((int)ct);
    txt(v, 34, 226, F_B9, C_TEXT, textdatum_t::baseline_left);
    drawUnit("*C", 34 + textW(v, F_B9) + 2, 226, F_9, 0x8C71);
  }
  // rechts: info-tegels
  float vb = valTime[PSEUDO_VBAT] ? vals[PSEUDO_VBAT] : 0;
  hrvCard(272, 40, 45, 54, LG("ACCU", "BATT"), vb > 0 ? String(vb, 1) : String("--"), "V", C_WHITE);
  hrvCard(272, 102, 45, 54, LG("LUCHT", "AIR"), valTime[0x0F] ? String((int)vals[0x0F]) : String("--"), LG("graden", "deg"), C_WHITE);
  hrvCard(272, 164, 45, 54, LG("RIT", "TRIP"), String(tripKm, tripKm < 100 ? 1 : 0), "km", C_WHITE);

  bool cel, batt; warnLamps(cel, batt);
  s2kCel(22, 18, cel);
  s2kBatt(298, 20, batt);
  if (!elmReady) txt(connStatus, kCx, 232, F_9, C_ORANGE, textdatum_t::baseline_center);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), kCx, 232, F_B9, C_CYAN, textdatum_t::baseline_center);
}


// ===========================================================================
//  Dashboard 8: Integra DC2 Type R (1995-2001)
//  Witte klokken, zwarte cijfers, rode wijzers. Grote toerenteller in het midden,
//  snelheid links (tot 240), temperatuur rechtsonder.
// ===========================================================================
void drawDc2() {
  ekStyle(C_EK_FACE, 0x18C3, C_EK_RED, 1.0f);
  STAT cv.fillScreen(C_EK_BODY);
  bool blink = dashBlink();
  float rpm = valTime[0x0C] ? rpmShown : 0, spd = valTime[0x0D] ? spdShown : 0;
  const uint16_t INK = 0x18C3;

  // snelheidsmeter links (onder de toerenteller)
  const float kSx = 58, kSy = 130, kSr = 56, kSf = kSr - 4;        // rechterrand x 114
  STAT ekDial(kSx, kSy, kSr, false);
  STAT ekTicks(kSx, kSy, kSf - 2, 240, 10, 2, 225, 270, 8, 4);
  STAT for (int i = 0; i < 7; i++) {
    float a = ekAng(i * 40, 240, 225, 270) * DEG_TO_RAD;
    aaBlit(gSpd[i], kSx + (kSf - 16) * cosf(a), kSy - (kSf - 16) * sinf(a), INK);
  }
  STAT aaBlit(gKmh, kSx, kSy + 22, 0x4208);
  DYN ekNeedle(kSx, kSy, ekAng(spd, 240, 225, 270), kSf - 7, 9, 1.3f);
  DYN ekHub(kSx, kSy, 6);
  DYN ekGlassOver(kSx, kSy, kSr - 5);

  // toerenteller (groot, iets naar rechts)
  const float kTx = 204, kTy = 112, kTr = 80, kTf = kTr - 5;       // linkerrand x 124
  STAT ekDial(kTx, kTy, kTr, blink);
  STAT aaArcBand(kTx, kTy, kTf - 12, kTf - 3, ekAng(RPM_SHIFT, RPM_MAX, 225, 270), ekAng(RPM_MAX, RPM_MAX, 225, 270), C_EK_RED);
  STAT ekTicks(kTx, kTy, kTf - 3, RPM_MAX, 250, 4, 225, 270, 12, 5);
  STAT for (int k = 0; k <= (int)(RPM_MAX / 1000) && k < 10; k++) {
    float a = ekAng(k * 1000.0f, RPM_MAX, 225, 270) * DEG_TO_RAD;
    float rn = numRadius(kTf - 15, 3, gTach[k].w, gTach[k].h, a);        // streepjes beginnen op kTf - 15
    aaBlit(gTach[k], kTx + rn * cosf(a), kTy - rn * sinf(a), k * 1000 >= RPM_SHIFT ? C_EK_RED : INK);
  }
  STAT aaBlit(gX1000, kTx, kTy - 28, 0x4208);
  // versnelling in een klein LCD-venster
  STAT cv.fillRoundRect(kTx - 19, YY(kTy + 24), 38, 28, 5, 0x9CD3);
  STAT cv.fillRoundRect(kTx - 18, YY(kTy + 25), 36, 26, 4, 0x18C3);
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  DYN seg7Draw(gs, kTx, kTy + 38, 18, C_S2K_ORG, 0x3100);
  DYN ekNeedle(kTx, kTy, ekAng(rpm, RPM_MAX, 225, 270), kTf - 9, 15, 1.7f);
  DYN ekHub(kTx, kTy, 9);
  DYN ekGlassOver(kTx, kTy, kTf);

  // temperatuur rechtsonder
  const float kMx = 290, kMy = 206, kMr = 28, kMf = kMr - 4;
  STAT ekDial(kMx, kMy, kMr, false);
  STAT aaArcBand(kMx, kMy, kMf - 8, kMf - 2, ekAng(setHotTemp - 40, 80, 135, 90), 45, C_EK_RED);
  STAT ekTicks(kMx, kMy, kMf - 2, 80, 20, 2, 135, 90, 6, 3);
  STAT aaBlit(gC, kMx + (kMf - 11) * cosf(135 * DEG_TO_RAD), kMy - (kMf - 11) * sinf(135 * DEG_TO_RAD) + 5, INK);
  STAT aaBlit(gH, kMx + (kMf - 11) * cosf(45 * DEG_TO_RAD), kMy - (kMf - 11) * sinf(45 * DEG_TO_RAD) + 5, C_EK_RED);
  float ct = valTime[0x05] ? tmpShown : 40;
  DYN ekNeedle(kMx, kMy, ekAng(ct - 40, 80, 135, 90), kMf - 5, 4, 1.0f);
  DYN ekHub(kMx, kMy, 3);
  DYN ekGlassOver(kMx, kMy, kMr - 5);

  bool cel, batt; warnLamps(cel, batt);
  DYN s2kCel(22, 222, cel);
  DYN s2kBatt(110, 224, batt);
  if (!(layer & 2)) {}
  else if (!elmReady) txt(connStatus, 4, 12, F_9, C_S2K_ORG, textdatum_t::baseline_left);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 4, 12, F_B9, C_CYAN, textdatum_t::baseline_left);
}

// ===========================================================================
//  Dashboard 9: CRX / Civic EF digitaal, jaren 80
//  Amber VFD-gloed: oplopende toerenbalkjes, grote segmentcijfers, balkmeters.
// ===========================================================================
static constexpr uint16_t C_VFD      = 0xFD80;   // amber
static constexpr uint16_t C_VFD_AMB  = 0xFF40;   // vlak voor het schakelpunt: fel geel-amber
static constexpr uint16_t C_VFD_RED  = 0xF8A2;
static constexpr uint16_t C_VFD_LBL  = 0x6A40;   // labels: gedempt amber
static constexpr uint16_t C_VFD_GHOST = 0x2080;  // uitgeschakelde segmenten
static constexpr uint16_t C_VFD_GLOW  = 0x3100;  // gloed rond de cijfers
#define CRX_N 40
void crxVBar(int x, int yTop, int yBot, float pct, bool valid, int redFrom, const char* lbl, const char* lo, const char* hi) {
  const int n = 10, h = (yBot - yTop) / n;
  int lit = valid ? constrain((int)roundf(pct / 100.0f * n), 0, n) : 0;
  for (int k = 0; k < n; k++) {
    int y = yBot - (k + 1) * h;
    uint16_t c = k >= redFrom ? C_VFD_RED : C_VFD;
    cv.fillRect(x, YY(y + 1), 22, h - 2, k < lit ? c : dim565(c, 0.10f));
  }
  cv.setFont(&fonts::Font0); cv.setTextSize(1); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(C_VFD_LBL);
  cv.drawString(hi, x + 11, YY(yTop - 10));
  cv.drawString(lo, x + 11, YY(yBot + 2));
  cv.drawString(lbl, x + 11, YY(yBot + 12));
}
void drawCrx() {
  cv.fillScreen(C_BLACK);                    // CRX: zwart, zoals een VFD-display
  cv.drawRoundRect(1, YY(1), W - 2, H - 2, 10, 0x2104);
  bool blink = shiftNow && (frameMs / 110) % 2 == 0;
  float rpm = valTime[0x0C] ? rpmShown : 0;

  // toerenbalkjes: oplopend in hoogte, groen -> oranje -> rood
  const float x0 = 14, pitch = 292.0f / CRX_N;
  const int base = 64;
  // vloeiend: zachte randen en het voorste staafje licht geleidelijk op
  const float litF = rpm / RPM_MAX * CRX_N;
  for (int i = 0; i < CRX_N; i++) {
    float segRpm = (i + 0.5f) / CRX_N * RPM_MAX;
    uint16_t c = segRpm >= RPM_SHIFT ? C_VFD_RED : (segRpm >= RPM_SHIFT - 1500 ? C_VFD_AMB : C_VFD);
    float fill = constrain(litF - i, 0.0f, 1.0f);
    if (blink && fill > 0) c = C_VFD_RED;
    uint16_t off = dim565(c, 0.10f);
    uint16_t col = fill >= 1 ? c : (fill <= 0 ? off : mix565(c, off, fill));
    aaBox(x0 + i * pitch, base - (8 + i * 0.95f), pitch - 2.0f, base, col);
  }
  cv.setFont(&fonts::Font0); cv.setTextSize(1); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(C_VFD_LBL);
  for (int k = 0; k <= (int)(RPM_MAX / 1000); k++)
    aaTextD(&AF_S, String(k).c_str(), (int)(x0 + k * 1000.0f / RPM_MAX * 292), base + 3, C_VFD_LBL, textdatum_t::top_center);
  cv.setTextDatum(textdatum_t::top_right);
  cv.drawString("x1000 RPM", 306, YY(base + 14));

  // grote snelheid
  char sb[5] = "   ";
  if (elmReady && valTime[0x0D]) snprintf(sb, sizeof(sb), "%3d", (int)vals[0x0D]);
  seg7Draw(sb, 150, 124, 60, C_VFD, C_VFD_GHOST, C_VFD_GLOW);
  txt("km/h", 231, 150, F_B9, C_VFD, textdatum_t::baseline_left);
  if (!elmReady) txt(connStatus, 160, 172, F_9, C_VFD, textdatum_t::baseline_center);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 160, 172, F_B9, C_CYAN, textdatum_t::baseline_center);

  // links temperatuur, rechts gas
  float ct = valTime[0x05] ? tmpShown : 40;
  crxVBar(12, 92, 162, (ct - TEMP_BAR_MIN) * 100.0f / (TEMP_BAR_MAX - TEMP_BAR_MIN), valTime[0x05], 8, "TEMP", "C", "H");
  crxVBar(286, 92, 162, valTime[0x11] ? relThrottle() : 0, valTime[0x11], 9, LG("GAS", "THR"), "0", "%");

  // onderste rij: versnelling, accu, inlaatlucht
  cv.drawFastHLine(10, YY(182), 300, 0x2900);
  cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(C_VFD_LBL);
  cv.drawString(LG("VERSN.", "GEAR"), 100, YY(186)); cv.drawString(LG("ACCU V", "BATT V"), 175, YY(186)); cv.drawString(LG("LUCHT C", "AIR C"), 250, YY(186));
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  seg7Draw(gs, 100, 214, 24, C_VFD, C_VFD_GHOST);
  seg7Draw(valTime[PSEUDO_VBAT] ? String(vals[PSEUDO_VBAT], 1).c_str() : "--", 175, 214, 24, C_VFD, 0);
  seg7Draw(valTime[0x0F] ? String((int)vals[0x0F]).c_str() : "--", 250, 214, 24, C_VFD, 0);

  bool cel, batt; warnLamps(cel, batt);
  s2kCel(30, 212, cel);
  s2kBatt(300, 214, batt);
}


// ===========================================================================
//  Dashboard 10: Civic Type R (FL5, 2023), digitale klok in "+R"-stijl
//  Schakellampjes bovenaan, schuine toerenbalk over de volle breedte, grote
//  snelheid, versnelling in een vak, info-tegels onderaan.
// ===========================================================================
// ---- gedeelde achtergrond: grafiet, naar onder iets lichter (zoals de FL5).
//      RGB565 heeft hier maar een paar tinten, dus zonder hulp zie je banden. Met
//      ordered dithering (4x4-patroon) lopen de tinten vloeiend in elkaar over.
//      Per regel herhaalt het patroon zich elke 4 pixels: die 4 worden 1x berekend.
void dashBg() {
  static const uint8_t BAYER[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  for (int r = 0; r < BAND && Y0 + r < H; r++) {
    int y = Y0 + r;
    float f = (float)y / (H - 1);
    f = f * f * (3 - 2 * f) * 0.85f + f * 0.15f;            // zachte S-curve: rustiger boven en onder
    float rv = 1.0f + 2.2f * f, gv = 2.0f + 5.5f * f, bv = 2.0f + 3.4f * f;
    uint16_t px[4];
    for (int i = 0; i < 4; i++) {
      float th = (BAYER[y & 3][i] + 0.5f) / 16.0f;
      int rr = (int)rv + ((rv - (int)rv) > th ? 1 : 0);
      int gg = (int)gv + ((gv - (int)gv) > th ? 1 : 0);
      int bb = (int)bv + ((bv - (int)bv) > th ? 1 : 0);
      uint16_t c = (uint16_t)((rr << 11) | (gg << 5) | bb);
      px[i] = (uint16_t)((c >> 8) | (c << 8));               // zoals het scherm het wil (bytes om)
    }
    if (curBuf) {
      uint16_t* row = curBuf + r * W;
      for (int x = 0; x < W; x += 4) { row[x] = px[0]; row[x + 1] = px[1]; row[x + 2] = px[2]; row[x + 3] = px[3]; }
    } else {
      uint16_t c = (uint16_t)((px[0] >> 8) | (px[0] << 8));
      cv.drawFastHLine(0, r, W, c);
    }
  }
}

// groot getal, gecentreerd op (cx, cy); zonder de grote cijfers valt hij terug op gewone tekst
void fl5Number(const char* s, float cx, float cy, uint16_t col) {
  aaTextD(&AF_HUGE, s, (int)cx, (int)cy, col, textdatum_t::middle_center);
}
void fl5Tile(int x, int y, const char* label, const String& val, const char* unit, float pct, bool valid, uint16_t barCol) {
  cv.fillRoundRect(x, YY(y), 74, 62, 6, 0x10A2);
  cv.drawFastHLine(x + 6, YY(y), 62, C_HONDA);                // rode accentlijn bovenop
  cv.setFont(&fonts::Font0); cv.setTextSize(1);
  cv.setTextDatum(textdatum_t::top_left); cv.setTextColor(0x8C71);
  cv.drawString(label, x + 7, YY(y + 7));
  String v = valid ? val : String("--");
  txt(v, x + 7, y + 38, F_B12, C_WHITE, textdatum_t::baseline_left);
  if (unit[0] && valid) {
    int vw = textW(v, F_B12);
    if (unit[0] == '*') drawUnit(unit, x + 9 + vw, y + 38, F_9, 0x8C71);
    else txt(unit, x + 10 + vw, y + 38, F_9, 0x8C71, textdatum_t::baseline_left);
  }
  cv.fillRect(x + 7, YY(y + 47), 60, 5, 0x2124);
  if (valid) cv.fillRect(x + 7, YY(y + 47), (int)(constrain(pct, 0.0f, 1.0f) * 60), 5, barCol);
}
void drawFl5() {
  dashBg();                                   // grafiet, naar onder iets lichter
  bool blink = shiftNow && (frameMs / 90) % 2 == 0;
  float rpm = valTime[0x0C] ? rpmShown : 0;
  bool shiftZone = rpm >= RPM_SHIFT;

  // schakellampjes: van buiten naar binnen, groen -> geel -> rood; bij schakelen knipperen
  const int nL = 6;
  const float lo = RPM_SHIFT - 2000;
  for (int k = 0; k < nL; k++) {
    bool on = rpm >= lo + (k + 1) * (RPM_SHIFT - lo) / nL;
    uint16_t c = k < 2 ? 0x07E6 : (k < 4 ? 0xFFE0 : 0xF800);
    if (shiftNow) { c = blink ? 0xF800 : 0x041F; on = true; }
    uint16_t cc = on ? c : 0x18C3;
    float dx = 66 - k * 11;
    aaDisc(160 - dx, 8, 3.2f, cc);
    aaDisc(160 + dx, 8, 3.2f, cc);
  }

  // toerenbalk: schuine segmenten, naar rechts iets hoger. Zacht getekend (randen met
  // gedeeltelijke dekking) en het voorste segment vult geleidelijk, dus geen stapjes.
  const int nSeg = 40, base = 46;
  const float bx0 = 10, pitch = 300.0f / nSeg, segW = pitch - 2.2f, shear = 0.45f;
  const float litF = rpm / RPM_MAX * nSeg;                     // hoeveel segmenten vol (met fractie)
  const int yTop = base - 27;
  if (base >= Y0 && yTop < Y0 + BAND) {
    for (int i = 0; i < nSeg; i++) {
      float segRpm = (i + 0.5f) / nSeg * RPM_MAX;
      bool red = segRpm >= RPM_SHIFT, amb = segRpm >= RPM_SHIFT - 1500;
      uint16_t on  = (red || blink) ? 0xF8A3 : (amb ? 0xFD20 : 0xE73C);
      uint16_t off = red ? 0x3000 : 0x2124;
      float fill = constrain(litF - i, 0.0f, 1.0f);
      uint16_t c = fill >= 1 ? on : (fill <= 0 ? off : mix565(on, off, fill));
      float hgt = 9 + i * 0.42f, top = base - hgt, xl = bx0 + i * pitch;
      int y0 = max((int)floorf(top), Y0), y1 = min(base, Y0 + BAND);
      for (int y = y0; y < y1; y++) {
        float cy = fminf((float)(y + 1), (float)base) - fmaxf((float)y, top);   // dekking verticaal
        if (cy <= 0) continue;
        if (cy > 1) cy = 1;
        float d = base - (y + 0.5f);                                // hoogte boven de basis
        float L = xl + shear * d, R = L + segW;
        int xa = max((int)floorf(L), 0), xb = min((int)ceilf(R), W);
        for (int x = xa; x < xb; x++) {
          float cx = fminf((float)(x + 1), R) - fmaxf((float)x, L);
          if (cx > 0) blendPx(x, y, c, cx * cy);
        }
      }
    }
  }
  cv.setFont(&fonts::Font0); cv.setTextSize(1); cv.setTextDatum(textdatum_t::top_center);
  for (int k = 0; k <= (int)(RPM_MAX / 1000); k++) {
    aaTextD(&AF_S, String(k).c_str(), (int)(bx0 + 2 + k * 1000.0f / RPM_MAX * 300), base + 4,
            k * 1000 >= RPM_SHIFT ? 0xF8A3 : 0x8C71, textdatum_t::top_center);
  }
  cv.setTextDatum(textdatum_t::top_right); cv.setTextColor(0x632C);
  cv.drawString("x1000 r/min", 312, YY(base + 15));

  // versnelling links in een vak
  cv.fillRoundRect(12, YY(72), 66, 78, 8, 0x0861);
  cv.drawRoundRect(12, YY(72), 66, 78, 8, shiftZone ? C_RED : 0x4208);
  cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_center); cv.setTextColor(0x8C71);
  cv.drawString(LG("VERSN.", "GEAR"), 45, YY(78));
  int g = elmReady ? currentGear() : 0;
  char gs[2] = {g > 0 ? (char)('0' + g) : '-', 0};
  fl5Number(gs, 45, 118, shiftZone ? 0xF8A3 : C_WHITE);

  // snelheid in het midden
  char sb[5];
  if (elmReady && valTime[0x0D]) snprintf(sb, sizeof(sb), "%d", (int)vals[0x0D]); else strcpy(sb, "--");
  fl5Number(sb, 168, 108, C_WHITE);
  if (!elmReady)       txt(connStatus, 168, 150, F_9, C_ORANGE, textdatum_t::baseline_center);
  else if (coldWarn()) txt(LG("MOTOR NOG KOUD", "ENGINE STILL COLD"), 168, 150, F_B9, C_CYAN, textdatum_t::baseline_center);
  else                 txt("km/h", 168, 150, F_9, 0x8C71, textdatum_t::baseline_center);

  // rechts: toerental en piek
  cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_right); cv.setTextColor(0x8C71);
  cv.drawString(LG("TOEREN", "RPM"), 312, YY(76));
  rightText(valTime[0x0C] ? String((int)(rpm / 10) * 10) : String("--"), 312, 104, F_B12, shiftZone ? 0xF8A3 : C_WHITE);
  cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_right); cv.setTextColor(0x8C71);
  cv.drawString(LG("PIEK", "PEAK"), 312, YY(116));
  rightText(peakRpm > 500 ? String((int)peakRpm) : String("--"), 312, 140, F_B9, 0xAD55);

  // rode scheidingslijn met accenten
  cv.fillRect(0, YY(158), W, 1, 0x3000);
  cv.fillRect(0, YY(157), 46, 3, C_HONDA);
  cv.fillRect(W - 46, YY(157), 46, 3, C_HONDA);

  // info-tegels
  float ct = valTime[0x05] ? tmpShown : 40;
  fl5Tile(6, 166, LG("MOTOR", "ENGINE"), String((int)ct), "*C", (ct - 40) / 80, valTime[0x05],
          ct >= setHotTemp ? C_RED : (ct < 60 ? C_CYAN : C_WHITE));
  float ia = vals[0x0F];
  fl5Tile(84, 166, LG("INLAAT", "INTAKE"), String((int)ia), "*C", (ia + 10) / 70, valTime[0x0F], C_WHITE);
  float vb = vals[PSEUDO_VBAT];
  fl5Tile(162, 166, LG("ACCU", "BATT"), String(vb, 1), "V", (vb - 11) / 4, valTime[PSEUDO_VBAT],
          (vb < setBattLow || vb > setBattHigh) ? C_ORANGE : C_WHITE);
  float th = valTime[0x11] ? relThrottle() : 0;
  fl5Tile(240, 166, LG("GAS", "THR"), String((int)th), "%", th / 100, valTime[0x11], C_HONDA);

  bool cel, batt; warnLamps(cel, batt);
  s2kCel(22, 10, cel);
  s2kBatt(298, 11, batt);
}

// ===========================================================================
//  Pagina "Accu"
// ===========================================================================
void drawBatt() {
  drawHeader(LG("Accu", "Battery"));
  float v = valTime[PSEUDO_VBAT] ? vals[PSEUDO_VBAT] : 0;
  bool running = elmReady && !engineOff();
  uint16_t vc = C_TEXT; String st;
  if (!elmReady || v <= 0) { st = "--"; vc = C_GREY; }
  else if (running) { st = v < 13.2f ? LG("laadt te weinig", "undercharging") : (v > 14.8f ? LG("spanning te hoog", "overcharging") : LG("laadt goed", "charging OK"));
                      vc = (v < 13.2f || v > 14.8f) ? C_ORANGE : C_GREEN; }
  else { st = v >= 12.6f ? LG("vol", "full") : (v >= 12.3f ? LG("half vol", "half full") : LG("bijna leeg", "nearly empty"));
         vc = v >= 12.4f ? C_GREEN : (v >= 12.1f ? C_ORANGE : C_RED); }
  drawRow(58,  LG("Spanning nu", "Voltage now"), v > 0 ? String(v, 2) : String("--"), "V", vc);
  drawRow(87,  running ? LG("Laden (motor aan)", "Charging") : LG("Rust (motor uit)", "Rest (engine off)"), st, "", vc);
  uint16_t cc; const char* verdict = crankVerdict(crankMin, cc);
  drawRow(116, LG("Rust voor start", "Rest before start"), crankRest > 0 ? String(crankRest, 2) : String("--"), "V", C_TEXT);
  drawRow(145, LG("Laagst bij starten", "Lowest cranking"), crankMin > 0 ? String(crankMin, 2) : String("--"), "V", cc);
  drawRow(174, LG("Oordeel", "Verdict"), verdict, "", cc);
  String hist = LG("Vorige starts:", "Last starts:");
  for (int i = 0; i < 5; i++) if (crankHist[i] > 0) hist += "  " + String(crankHist[i], 1);
  if (crankHist[0] <= 0) hist += LG("  nog geen", "  none yet");
  fitText(hist, 6, 205, F_9, C_GREY, textdatum_t::baseline_left, 308);
  centerText(engineOff() ? LG("Start de motor: de test gaat vanzelf", "Start the engine: the test is automatic") : LG("lang drukken = geschiedenis wissen", "long press = clear history"), 232, F_9, C_HINT);
}

// ===========================================================================
//  Pagina "Rit terugkijken"
// ===========================================================================
#define RPC_X0 34
#define RPC_Y0 60
#define RPC_W  280
#define RPC_H  116
#define RPB_Y  206
void drawReplay() {
  drawHeader(LG("Rit terugkijken", "Trip replay"));
  // knoppen onderin: ouder / nieuwer
  for (int b = 0; b < 2; b++) {
    int x = b ? 164 : 60;
    cv.fillRoundRect(x, YY(RPB_Y), 96, 28, 6, C_PANEL);
    cv.drawRoundRect(x, YY(RPB_Y), 96, 28, 6, C_HONDA);
    txt(b ? LG("Nieuwer", "Newer") : LG("Ouder", "Older"), x + 48, RPB_Y + 19, F_B9, C_TEXT, textdatum_t::baseline_center);
  }
  if (rpState != 2) {
    centerText(rpState == 1 ? LG("Rit laden...", "Loading trip...") : (rpState == 0 ? LG("Even geduld...", "Please wait...") : rpMsg), 125, F_B12, C_TEXT, true);
    return;
  }
  textAt(rpName, 6, 52, F_9, C_TEXT);
  rightText(String(rpFileIdx + 1) + LG(" van ", " of ") + String(rpFileCount), 314, 52, F_9, C_GREY);
  // grafiekvlak
  cv.fillRect(RPC_X0, YY(RPC_Y0), RPC_W, RPC_H, 0x0841);
  float spdMax = fmaxf(80, ceilf(rpMaxSpd / 40) * 40);
  for (int k = 1; k < 4; k++) {
    int y = RPC_Y0 + RPC_H - k * RPC_H / 4;
    for (int x = RPC_X0; x < RPC_X0 + RPC_W; x += 4) cv.drawPixel(x, YY(y), 0x2945);
  }
  cv.drawRect(RPC_X0, YY(RPC_Y0), RPC_W, RPC_H, C_DKGREY);
  cv.setFont(&fonts::Font0); cv.setTextSize(1); cv.setTextColor(0xF904);
  cv.setTextDatum(textdatum_t::middle_right);
  cv.drawString(String((int)(RPM_MAX / 1000)).c_str(), RPC_X0 - 4, YY(RPC_Y0 + 3));
  cv.drawString(String((int)(RPM_MAX / 2000)).c_str(), RPC_X0 - 4, YY(RPC_Y0 + RPC_H / 2));
  cv.drawString("0", RPC_X0 - 4, YY(RPC_Y0 + RPC_H - 3));
  cv.setTextDatum(textdatum_t::top_left);
  cv.drawString("x1000 rpm", RPC_X0 + 4, YY(RPC_Y0 + 3));
  cv.setTextColor(C_CYAN); cv.setTextDatum(textdatum_t::top_right);
  cv.drawString((String((int)spdMax) + " km/h").c_str(), RPC_X0 + RPC_W - 3, YY(RPC_Y0 + 3));
  // lijnen: toerental (rood) en snelheid (cyaan)
  float px = -1, pyR = 0, pyS = 0;
  for (int i = 0; i < rpPoints; i++) {
    float x = RPC_X0 + (i + 0.5f) * RPC_W / rpPoints;
    float yR = rpRpm[i] >= 0 ? RPC_Y0 + RPC_H - 2 - rpRpm[i] / RPM_MAX * (RPC_H - 4) : -1;
    float yS = rpSpd[i] >= 0 ? RPC_Y0 + RPC_H - 2 - rpSpd[i] / spdMax * (RPC_H - 4) : -1;
    if (px >= 0) {
      if (yS >= 0 && pyS >= 0) aaLine(px, pyS, x, yS, 0.6f, C_CYAN);
      if (yR >= 0 && pyR >= 0) aaLine(px, pyR, x, yR, 0.6f, 0xF904);
    }
    px = x; pyR = yR; pyS = yS;
  }
  // samenvatting
  String sum = fmtTime((uint32_t)(rpDur * 1000)) + "   max " + String((int)rpMaxRpm) + " rpm   " +
               String((int)rpMaxSpd) + " km/h   " + String(rpKm, 1) + " km";
  centerText(sum, 194, F_9, C_TEXT);
}

// ===========================================================================
//  Pagina "Verbruik"
// ===========================================================================
#define FUEL_BY 204
void drawFuel() {
  drawHeader(LG("Verbruik", "Fuel use"));
  bool on = elmReady && fresh(0x0C, 3000);
  float spd = fresh(0x0D, 3000) ? vals[0x0D] : 0;
  char big[12]; const char* unit;
  if (!on) { strcpy(big, "--"); unit = LG("motor uit", "engine off"); }
  else if (spd > 5) { snprintf(big, sizeof(big), "%.1f", fminf(fuelLph / spd * 100, 99.9f)); unit = "l/100 km"; }
  else { snprintf(big, sizeof(big), "%.1f", fuelLph); unit = LG("l per uur", "l per hour"); }
  seg7Draw(big, 96, 76, 40, C_S2K_ORG, 0x2900);
  txt(unit, 186, 72, F_B12, C_TEXT, textdatum_t::baseline_left);
  txt(LG("verbruik nu", "fuel use now"), 186, 92, F_9, C_GREY, textdatum_t::baseline_left);

  float tAvg = tripKm > 0.5 ? (float)(tripFuelL / tripKm * 100) : 0;
  drawRowS(122, LG("Deze rit", "This trip"), (tAvg > 0 ? String(String(tAvg, 1) + " l/100   ") : String("--   ")) + String(tripFuelL, 2) + " l", "", C_TEXT);
  drawRowS(144, LG("Kosten deze rit", "Cost this trip"), String(tripFuelL * setFuelPrice, 2), "euro", C_TEXT);
  float tk = kmNow() - tankKm0, avg = fuelAvgTank();
  drawRowS(166, LG("Sinds tanken", "Since refuel"), String((int)tk) + " km   " + String(tankFuelL, 1) + " l" +
           (avg > 0 ? String("   " + String(avg, 1) + " l/100") : String("")), "", C_TEXT);
  float useAvg = avg > 0 ? avg : (tAvg > 0 ? tAvg : 0);
  float left = setTankL - (float)tankFuelL;
  drawRowS(188, LG("Actieradius", "Range"), useAvg > 0 ? String((int)fmaxf(0, left / useAvg * 100)) : String("--"), "km",
           left < 7 ? C_ORANGE : C_TEXT);
  // getankt invoeren: -  [ 32.5 l: bijstellen ]  +
  float shown = fuelEntry > 0 ? fuelEntry : (float)tankFuelL;
  drawBtn(4, FUEL_BY, 52, 30, "-", C_HONDA);
  drawBtn(264, FUEL_BY, 52, 30, "+", C_HONDA);
  drawBtn(60, FUEL_BY, 200, 30, LG("Getankt ", "Refuelled ") + String(shown, 1) + " l: OK", fuelEntry > 0 ? C_GREEN : C_DKGREY);
}

// ===========================================================================
//  Pagina "Mengsel & lambda"
// ===========================================================================
void drawLambda() {
  drawHeader(LG("Mengsel & lambda", "Mixture & lambda"));
  bool on = elmReady;
  bool hs = fresh(0x06, 10000), hl = fresh(0x07, 30000);
  float st = hs ? vals[0x06] : 0, lt = hl ? vals[0x07] : 0, tot = st + lt;
  auto tcol = [](float v) -> uint16_t { v = fabsf(v); return v <= 10 ? C_GREEN : (v <= 20 ? C_ORANGE : C_RED); };
  drawRowS(58, LG("Korte correctie", "Short-term trim"), hs ? String(st, 1) : String("--"), "%", hs ? tcol(st * 1.5f) : C_TEXT);
  drawRowS(80, LG("Lange correctie", "Long-term trim"), hl ? String(lt, 1) : String("--"), "%", hl ? tcol(lt) : C_TEXT);
  drawRowS(102, LG("Totaal", "Total"), (hs || hl) ? String(tot, 1) : String("--"), "%", (hs || hl) ? tcol(tot) : C_TEXT);
  bool ho = fresh(0x14, 5000);
  int sw = o2Switches10s();
  drawRowS(124, LG("Lambdasonde", "O2 sensor"), ho ? String(String(vals[0x14], 2) + " V   " + String(sw) + "x/10 s") : String("--"), "", C_TEXT);
  // grafiek van de sondespanning (0 - 1 V)
  const int GX = 8, GY = 136, GW = 304, GH = 64;
  cv.fillRect(GX, YY(GY), GW, GH, 0x0841);
  cv.drawRect(GX, YY(GY), GW, GH, C_DKGREY);
  int y45 = GY + GH - 2 - (int)(0.45f * (GH - 4));
  for (int x = GX + 2; x < GX + GW - 2; x += 4) cv.drawPixel(x, YY(y45), 0x4208);
  cv.setFont(&fonts::Font0); cv.setTextDatum(textdatum_t::top_left); cv.setTextColor(C_GREY);
  cv.drawString(LG("rijk", "rich"), GX + 3, YY(GY + 3)); cv.drawString(LG("arm", "lean"), GX + 3, YY(GY + GH - 10));
  float px = -1, py = 0;
  for (int i = 0; i < o2Cnt; i++) {
    int k = (o2Head - o2Cnt + i + O2_N) % O2_N;
    float v = fminf(o2Buf[k] / 200.0f, 1.0f);
    float x = GX + 2 + (float)i * (GW - 4) / (O2_N - 1), y = GY + GH - 2 - v * (GH - 4);
    if (px >= 0) aaLine(px, py, x, y, 0.6f, C_CYAN);
    px = x; py = y;
  }
  // oordeel
  String msg; uint16_t mc = C_GREEN;
  if (!on) { msg = LG("Niet verbonden", "Not connected"); mc = C_GREY; }
  else if (!supported[0x06] && !supported[0x07] && !supported[0x14]) { msg = LG("Niet ondersteund door de ECU", "Not supported by the ECU"); mc = C_GREY; }
  else if (fresh(0x05, 30000) && vals[0x05] < 70) { msg = LG("Motor nog koud: mengsel nog niet geregeld", "Engine cold: mixture not in closed loop"); mc = C_CYAN; }
  else if (!(hs || hl)) { msg = LG("Correcties lezen...", "Reading fuel trims..."); mc = C_GREY; }
  else if (tot > 20)  { msg = LG("Veel te arm: valse lucht? brandstofdruk?", "Far too lean: vacuum leak? fuel pressure?"); mc = C_RED; }
  else if (tot > 10)  { msg = LG("Wat arm: valse lucht of vuile injector?", "Bit lean: vacuum leak or dirty injector?"); mc = C_ORANGE; }
  else if (tot < -20) { msg = LG("Veel te rijk: lekkende injector? sonde?", "Far too rich: leaking injector? sensor?"); mc = C_RED; }
  else if (tot < -10) { msg = LG("Wat rijk: injector, sonde of drukregelaar?", "Bit rich: injector, sensor or regulator?"); mc = C_ORANGE; }
  else if (ho && o2Cnt > 40 && sw == 0 && fresh(0x0C, 3000) && vals[0x0C] > 1200) { msg = LG("Sonde wisselt niet: traag of defect?", "Sensor not switching: slow or faulty?"); mc = C_ORANGE; }
  else msg = LG("Mengsel in orde", "Mixture OK");
  centerText(msg, 224, F_B9, mc);
}

// ===========================================================================
//  Pagina "Zelftests (APK)"
// ===========================================================================
void drawReady() {
  drawHeader(LG("Zelftests (APK)", "Readiness tests"));
  if (!elmReady) { centerText(LG("Niet verbonden", "Not connected"), 120, F_B18, C_GREY, true); return; }
  if (!rdyValid) { centerText(LG("Lezen...", "Reading..."), 120, F_B12, C_TEXT); return; }
  int codes = rdy[0] & 0x7F;
  bool mil = rdy[0] & 0x80;
  textAt(mil ? LG("Storingslamp AAN", "Engine light ON") : LG("Storingslamp uit", "Engine light off"), 8, 56, F_B9, mil ? C_RED : C_GREEN);
  rightText(String(codes) + (codes == 1 ? LG(" foutcode", " code") : LG(" foutcodes", " codes")), 312, 56, F_B9, codes ? C_ORANGE : C_GREY);
  static const char* CONT[3] = {"Ontsteking", "Brandstof", "Onderdelen"};
  static const char* NONC[8] = {"Katalysator", "Verw. kat.", "Verdamping", "Sec. lucht", "Airco", "Lambdasonde", "Sondeverw.", "EGR"};
  int n = 0, notReady = 0;
  auto item = [&](const char* name, bool done) {
    int x = n % 2 ? 164 : 8, y = 84 + (n / 2) * 22;
    rowLabel(name, x, y, F_9, C_TEXT, 146 - textW(done ? LG("klaar", "ready") : LG("nog niet", "not yet"), F_B9) - 5);
    rightText(done ? LG("klaar", "ready") : LG("nog niet", "not yet"), x + 146, y, F_B9, done ? C_GREEN : C_ORANGE);
    n++; if (!done) notReady++;
  };
  for (int b = 0; b < 3; b++) if (rdy[1] & (1 << b)) item(tr(CONT[b]), !(rdy[1] & (0x10 << b)));
  for (int b = 0; b < 8; b++) if (rdy[2] & (1 << b)) item(tr(NONC[b]), !(rdy[2] & (1 << b) & rdy[3]));
  if (n == 0) centerText(LG("Geen zelftests gemeld", "No readiness tests reported"), 130, F_12, C_GREY);
  if (mil) centerText(LG("Storingslamp aan: eerst de foutcode oplossen", "Engine light on: fix the fault first"), 224, F_B9, C_RED);
  else if (notReady == 0) centerText(LG("Alle zelftests klaar", "All tests ready"), 224, F_B12, C_GREEN);
  else centerText(String(notReady) + LG(" nog niet klaar: rij nog een paar ritten", " not ready: drive a few more trips"), 224, F_B9, C_ORANGE);
}

// ===========================================================================
//  Pagina "Freeze frame"
// ===========================================================================
void drawFreeze() {
  drawHeader("Freeze frame");
  if (!elmReady) { centerText(LG("Niet verbonden", "Not connected"), 120, F_B18, C_GREY, true); return; }
  if (frzState <= 1) { centerText(LG("Lezen...", "Reading..."), 120, F_B12, C_TEXT); return; }
  if (frzState == 3) {
    centerText(LG("Geen freeze frame", "No freeze frame"), 110, F_B18, C_GREEN, true);
    centerText(LG("Wordt opgeslagen zodra er een foutcode komt", "Stored when a fault code is set"), 145, F_9, C_GREY);
    centerText(LG("lang drukken = opnieuw lezen", "long press = read again"), 232, F_9, C_HINT);
    return;
  }
  textAt(LG("Opgeslagen bij", "Stored with"), 8, 60, F_12, C_GREY);
  rightText(frzDtc, 312, 62, F_B18, C_ORANGE, true);
  for (int i = 0; i < FRZ_N; i++) {
    const PidDef* p = findPid(FRZ_PIDS[i]);
    int x = i % 2 ? 164 : 8, y = 96 + (i / 2) * 26;
    int uw = unitW(p->unit, F_9);
    String v = frzHave[i] ? String(frzVal[i], (unsigned int)p->dec) : String("--");
    rowLabel(tr(p->name), x, y, F_9, C_GREY, 146 - uw - (uw ? 3 : 0) - textW(v, F_B9) - 5);
    rightText(v, x + 146 - uw - (uw ? 3 : 0), y, F_B9, C_TEXT);
    if (uw) drawUnit(p->unit, x + 146 - uw, y, F_9, C_GREY);
  }
  centerText(LG("lang drukken = opnieuw lezen", "long press = read again"), 232, F_9, C_HINT);
}

// ===========================================================================
//  Pagina "Onderhoud"
// ===========================================================================
#define SVC_Y0 38
#define SVC_RH 39
#define SVC_BY 196
void drawService() {
  drawHeader(LG("Onderhoud", "Maintenance"));
  for (int i = 0; i < 4; i++) {
    int y = SVC_Y0 + i * SVC_RH;
    float left = svcLeft(i), used = (kmNow() - svcDone[i]) / fmaxf(*SVC[i].interval, 1);
    uint16_t c = left < 0 ? C_RED : (left < fminf(1000, *SVC[i].interval * 0.1f) ? C_ORANGE : C_GREEN);
    if (i == svcSel) cv.drawRoundRect(3, YY(y), 314, SVC_RH - 3, 6, C_HONDA);
    textAt(tr(SVC[i].name), 10, y + 18, F_B9, C_TEXT);
    String s = left < 0 ? String(String((int)-left) + LG(" km te laat", " km overdue")) : String(LG("nog ", "") + String((int)left) + LG(" km", " km left"));
    rightText(s, 310, y + 18, F_B9, c);
    cv.fillRoundRect(10, YY(y + 24), 300, 7, 3, C_DKGREY);
    int bw = (int)(constrain(used, 0.0f, 1.0f) * 300);
    if (bw > 2) cv.fillRoundRect(10, YY(y + 24), bw, 7, 3, c);
  }
  bool conf = millis() < svcConfirmUntil;
  drawBtn(4, SVC_BY, 98, 30, "-500 km", C_HONDA);
  drawBtn(111, SVC_BY, 98, 30, conf ? LG("Zeker?", "Sure?") : LG("Gedaan", "Done"), conf ? C_ORANGE : C_GREEN, conf ? C_ORANGE : C_TEXT);
  drawBtn(218, SVC_BY, 98, 30, "+500 km", C_HONDA);
  aaTextD(&AF_S, LG("tik een regel; -/+ = resterende km bijstellen", "tap a line; -/+ = adjust km left"), W / 2, 238, C_HINT, textdatum_t::baseline_center);
}

// ---- korte melding bij het wisselen van dashboard
static const char* DASH_NAMES[] = {"Klassiek", "S2000", "EK9 Type R", "Civic FD2", "Civic EJ9", "NSX", "HR-V 2021",
                                   "Integra DC2 Type R", "CRX digitaal", "Civic Type R FL5"};
#define N_DASH 10
static uint32_t toastUntil = 0;
static const char* toastText = "";
void drawToast() {
  cv.fillRoundRect(20, YY(96), 280, 44, 10, 0x10A2);
  cv.drawRoundRect(20, YY(96), 280, 44, 10, C_HONDA);
  fitText(toastText, 160, 125, F_B12, C_WHITE, textdatum_t::baseline_center, 264, true);
}

void drawInfo() {
  drawHeader("Info");
  if (BOARD_S3) drawRow(60, LG("Helderheid", "Brightness"), String(blNow * 100 / 255) + "%", "", C_TEXT);
  else drawRow(60,  LG("Licht / helder.", "Light / bright."), String(ldrRaw) + " / " + String(blNow * 100 / 255) + "%", "", C_TEXT);
  drawRow(91,  LG("Beeld / OBD", "Frame / OBD"), String(frameTook) + " ms / " + String(obdRate, 1) + "/s", "", C_TEXT);
  int g = currentGear();
  drawRow(122, "km/h per 1000", gearRatio > 0 ? String(gearRatio, 1) : String("--"), "", C_TEXT);
  drawRow(153, LG("Versnelling", "Gear"), g > 0 ? String(g) : String("-"), "", C_TEXT);
  drawRow(184, LG("SD-kaart", "SD card"), String(sdInfo), "", sdOk ? C_GREEN : C_ORANGE);
  String ln = logName.length() ? logName.substring(logName.lastIndexOf('/') + 1) : String("-");
  drawRow(215, LG("Logboek", "Log"), logOn ? String(ln + " (" + String(logLines) + ")") : String(LG("uit", "off")), "", logOn ? C_GREEN : C_GREY);
  if (!BOARD_S3) aaTextD(&AF_S, LG("lang drukken = aanraken kalibreren", "long press = calibrate touch"), W / 2, 237, C_HINT, textdatum_t::baseline_center);
}

// ---- opstartscherm: donker, de naam in het midden, daaronder een dunne laadlijn
static float bootProg = 0;                 // 0..1
static const char* bootMsg = "";
#define BOOT_LX  60                        // laadlijn: links, breedte, hoogte op het scherm
#define BOOT_LW  200
#define BOOT_LY  142
void splashBg() {                          // bijna zwart, met een zwakke rode gloed achter de naam
  static const uint8_t BAYER[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  for (int r = 0; r < BAND && Y0 + r < H; r++) {
    int y = Y0 + r;
    float dy = (y - 116) / 92.0f;
    for (int x = 0; x < W; x++) {
      float dx = (x - 160) / 190.0f, g = fmaxf(0, 1 - dx * dx - dy * dy);
      float rv = g * g * 4.2f + (BAYER[y & 3][x & 3] + 0.5f) / 16.0f;
      putPx(x, y, (uint16_t)((int)rv << 11));
    }
  }
}
void drawSplash() {
  splashBg();
  // "HondaOBD" wit en "Dash" rood, samen precies in het midden
  const char *a = "HondaOBD ", *b = "Dash";
  int wa = textW(a, F_B18), x = (W - wa - textW(b, F_B18)) / 2;
  textAt(a, x, 124, F_B18, 0xEF7D);
  textAt(b, x + wa, 124, F_B18, 0xE0A3);
  // laadlijn: donkere goot, rode vulling met een lichte kop
  aaBox(BOOT_LX, BOOT_LY, BOOT_LW, BOOT_LY + 3, 0x2104);
  float fw = constrain(bootProg, 0.0f, 1.0f) * BOOT_LW;
  if (fw > 0) {
    aaBox(BOOT_LX, BOOT_LY, fw, BOOT_LY + 3, 0xD000);
    float hw = fminf(fw, 10);
    aaBox(BOOT_LX + fw - hw, BOOT_LY, hw, BOOT_LY + 3, 0xFB4D);
  }
  centerText(bootMsg, 168, F_9, 0x73AE);
  aaTextD(&AF_S, "v" FW_VERSION, W / 2, 222, 0x4208, textdatum_t::top_center);
}

// laadbalk vloeiend naar een nieuwe stand laten lopen
void bootStep(float target, const char* msg) {
  bootMsg = msg;
  float from = bootProg;
  const int steps = 6;
  for (int i = 1; i <= steps; i++) {
    bootProg = from + (target - from) * i / steps;
    renderFrame(drawSplash, false);
  }
  Serial.printf(LG("[opstarten] %6lu ms %3d%%  %s\n", "[boot] %6lu ms %3d%%  %s\n"), (unsigned long)millis(), (int)(target * 100), msg);
  Serial.flush();                                     // direct versturen: bij vastlopen niets kwijt
}

void drawRestart() {
  centerText(LG("Instelling opgeslagen", "Setting saved"), 110, F_B12, C_TEXT, true);
  centerText(LG("Herstarten...", "Restarting..."), 145, F_12, C_HINT);
}

// ---------------------------------------------------------------- frame opbouwen
static void (*curDraw)() = nullptr;
static const Page* curPage = nullptr;
void drawListCur() { drawList(*curPage); }

void drawShiftOverlay() {
  for (int i = 0; i < 8; i++) cv.drawRect(i, YY(i), W - 2 * i, H - 2 * i, C_RED);
  cv.fillRoundRect(60, YY(80), 200, 76, 10, C_RED);
  centerText("SHIFT!", 134, F_B24, C_WHITE);
}

// ---- paginaknoppen: na een tik verschijnen links- en rechtsboven twee knoppen die
//      ~1,5 s blijven staan en dan wegfaden (bovenin, vrij van de knoppen onderaan), zodat duidelijk is waar je tikt om te wisselen.
#define NAV_SHOW_MS  1500         // totale tijd zichtbaar
#define NAV_FADE_MS  700          // waarvan de laatste zoveel ms wegfaden
static uint32_t navT = 0;         // moment van de laatste tik (0 = niet tonen)
static int8_t   navSide = 0;      // -1 = links getikt, 1 = rechts getikt
static char     navTitle[28] = "";
void navShow(int side) {
  navSide = side; navT = millis(); if (!navT) navT = 1;
  if (!pages.empty()) { strncpy(navTitle, pages[pageIdx].title.c_str(), sizeof(navTitle) - 1); navTitle[sizeof(navTitle) - 1] = 0; }
}
float navAlpha() {
  if (!navT) return 0;
  uint32_t t = millis() - navT;
  if (t >= NAV_SHOW_MS) return 0;
  if (t < NAV_SHOW_MS - NAV_FADE_MS) return 1;
  float f = 1.0f - (float)(t - (NAV_SHOW_MS - NAV_FADE_MS)) / NAV_FADE_MS;
  return f * f * (3 - 2 * f);                                  // zacht uitlopen
}
// afgeronde rechthoek met zachte randen, gemengd met dekking op wat er al staat
void aaRoundBoxA(float x, float y, float w, float h, float r, uint16_t c, float op) {
  int xa = max((int)floorf(x), 0), xb = min((int)ceilf(x + w), W);
  int ya = max((int)floorf(y), Y0), yb = min((int)ceilf(y + h), Y0 + BAND);
  for (int yy = ya; yy < yb; yy++)
    for (int xx = xa; xx < xb; xx++) {
      float px = xx + 0.5f, py = yy + 0.5f;
      float qx = fmaxf(fabsf(px - (x + w / 2)) - (w / 2 - r), 0);
      float qy = fmaxf(fabsf(py - (y + h / 2)) - (h / 2 - r), 0);
      float d = sqrtf(qx * qx + qy * qy) - r;                  // < 0 = binnen
      float a = fminf(fmaxf(0.5f - d, 0), 1);
      if (a > 0) blendPx(xx, yy, c, a * op);
    }
}
void drawNavHint() {
  float a = navAlpha();
  if (a <= 0.02f) return;
  const float bw = 54, bh = 36, by = 4;                    // bovenin
  if (by > Y0 + BAND || by + bh < Y0) return;                  // alleen in de bovenste stroken
  for (int s = -1; s <= 1; s += 2) {
    float bx = s < 0 ? 6 : W - 6 - bw;
    bool hit = s == navSide;
    aaRoundBoxA(bx - 1, by - 1, bw + 2, bh + 2, 9, hit ? 0xF9E7 : C_HONDA, a);       // rand
    aaRoundBoxA(bx, by, bw, bh, 8, hit ? C_HONDA : 0x18E3, a * 0.92f);               // vlak
    float cx = bx + bw / 2, cy = by + bh / 2, d = s * 6.0f;                          // pijl < of >
    aaLineA(cx - d, cy - 9, cx + d, cy, 1.6f, C_WHITE, a);
    aaLineA(cx + d, cy, cx - d, cy + 9, 1.6f, C_WHITE, a);
  }
  if (navTitle[0]) {                                           // naam van de nieuwe pagina in het midden
    aaRoundBoxA(70, by + 6, 180, bh - 12, 8, 0x0841, a * 0.85f);
    if (a > 0.15f) txt(navTitle, 160, (int)(by + bh / 2 + 5), F_9, mix565(C_WHITE, 0x0841, a), textdatum_t::baseline_center);
  }
}

// ---- tekenen over twee cores: core 1 de stroken 0, 2, 4 en core 0 tegelijk 1 en 3
static void (*rfFn)() = nullptr;
static bool rfOverlay = false;
static bool rfOwnBg = false, rfToast = false, rfNav = false;
static volatile int rfBand = 0;
static SemaphoreHandle_t rfGo = nullptr, rfDone = nullptr;

// Controlegetal per strook: een strook die precies hetzelfde is als in het vorige
// beeld hoeft niet opnieuw naar het scherm (scheelt veel tijd, vooral op de ILI9341).
static uint32_t bandSum[H / BAND + 1];
static uint32_t lastFullPush = 0;
static inline uint32_t bandHash(LGFX_Sprite& sp) {
  const uint32_t* p = (const uint32_t*)sp.getBuffer();
  uint32_t h = 2166136261u;
  for (int i = 0; i < W * BAND / 2; i++) h = (h ^ p[i]) * 16777619u;
  return h;
}
static inline void pushBand(LGFX_Sprite& sp, int b, bool force) {
  uint32_t h = bandHash(sp);
  if (!force && h == bandSum[b]) return;
  bandSum[b] = h;
  sp.pushSprite(0, b * BAND);
}

// Vaste laag (Hosyond): de wijzerplaten zelf veranderen niet. Die worden 1 keer getekend en in het PSRAM bewaard;
// per beeld worden ze gekopieerd en komen alleen wijzers, cijfers en lampjes er opnieuw overheen.
#if BOARD_S3
static uint16_t* layBuf[2] = {nullptr, nullptr};         // [1] = met oplichtende schakelrand
static uint32_t  layKey[2][H / BAND];
static bool drawLayered(int band) {
  const int sl = rfKey & 1;
  if (!rfKey || !layBuf[sl]) return false;
  uint16_t* p = layBuf[sl] + band * W * BAND;
  if (layKey[sl][band] == rfKey) memcpy(curBuf, p, W * BAND * 2);
  else {
    layer = 1; rfFn();
    memcpy(p, curBuf, W * BAND * 2);
    layKey[sl][band] = rfKey;
  }
  layer = 2; rfFn();
  layer = 3;
  return true;
}
#endif

static void drawBand(int band) {
  curY0 = band * BAND;
  curBuf = (uint16_t*)cv.getBuffer();
#if BOARD_S3
  if (!drawLayered(band))
#endif
  { if (!rfOwnBg) drawBackground(); rfFn(); }
  if (rfOverlay) drawShiftOverlay();
  if (rfToast) drawToast();
  if (rfNav) drawNavHint();
}

void renderWorker(void*) {
  curSpr = &sprB;
  for (;;) {
    xSemaphoreTake(rfGo, portMAX_DELAY);
    drawBand(rfBand);
    xSemaphoreGive(rfDone);
  }
}

void renderFrame(void (*fn)(), bool overlay) {
  rfFn = fn; rfOverlay = overlay;
  const int nb = H / BAND;
  bool force = millis() - lastFullPush > 1000;            // 1x per seconde alles: scherm blijft altijd kloppen
  if (force) lastFullPush = millis();
  lcd.startWrite();
  for (int b = 0; b < nb; b += 2) {
    bool pair = (b + 1 < nb) && rfGo;
    if (pair) { rfBand = b + 1; xSemaphoreGive(rfGo); }   // andere core begint aan de volgende strook
    drawBand(b);
    pushBand(sprA, b, force);
    if (pair) {
      xSemaphoreTake(rfDone, portMAX_DELAY);
      pushBand(sprB, b + 1, force);
    } else if (b + 1 < nb) {                               // (zonder hulptaak: alles op deze core)
      drawBand(b + 1);
      pushBand(sprA, b + 1, force);
    }
  }
  lcd.endWrite();
  curY0 = 0;
}

// RGB-led met PWM (actief laag: 0 = vol aan). Rood en groen samen = geel.
void ledBegin() {
#if BOARD_S3
  // WS2812: niets in te stellen
#elif ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_LED_R, 5000, 8);
  ledcAttach(PIN_LED_G, 5000, 8);
  ledcAttach(PIN_LED_B, 5000, 8);
#else
  ledcSetup(4, 5000, 8); ledcAttachPin(PIN_LED_R, 4);
  ledcSetup(5, 5000, 8); ledcAttachPin(PIN_LED_G, 5);
  ledcSetup(6, 5000, 8); ledcAttachPin(PIN_LED_B, 6);
#endif
}
void ledRGB(int r, int g, int b) {
  r = constrain(r, 0, 255); g = constrain(g, 0, 255); b = constrain(b, 0, 255);
#if BOARD_S3
  static int last = -1;                                // alleen bij verandering sturen; op halve kracht, hij is erg fel
  int v = (r / 2) << 16 | (g / 2) << 8 | (b / 2);
  if (v != last) { last = v; rgbLedWrite(PIN_LED_RGB, r / 2, g / 2, b / 2); }
#elif ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_LED_R, 255 - r);
  ledcWrite(PIN_LED_G, 255 - g);
  ledcWrite(PIN_LED_B, 255 - b);
#else
  ledcWrite(4, 255 - r);
  ledcWrite(5, 255 - g);
  ledcWrite(6, 255 - b);
#endif
}
void ledRG(int r, int g) { ledRGB(r, g, 0); }
void updateLed(bool shiftBlink) {
#if LED_SHIFT
  if (shiftNow) { ledRG(shiftBlink ? 255 : 0, 0); return; }   // schakellamp: rood knipperen
#endif
#if LED_RPM
  if (!elmReady) {                                             // geen verbinding: blauw in- en uitfaden
    float ph = (millis() % LED_NC_PERIOD) / (float)LED_NC_PERIOD;
    float a = 0.5f - 0.5f * cosf(ph * 2 * PI);                  // 0 -> 1 -> 0
    ledRGB(0, 0, (int)(a * a * LED_NC_MAX));
    return;
  }
  if (coldWarn()) { bool on = (millis() / 300) % 2; ledRGB(0, on ? 120 : 0, on ? 160 : 0); return; }
  float rpm = fresh(0x0C, 2000) ? vals[0x0C] : 0;             // geen toerental = motor uit
  if (rpm <= LED_IDLE_RPM) { ledRGB(LED_RED_LVL, 0, 2); return; }   // Honda-rood
  float f = constrain((rpm - LED_IDLE_RPM) / (RPM_SHIFT - LED_IDLE_RPM), 0.0f, 1.0f);
  float lvl = LED_IDLE_LVL + f * f * (255 - LED_IDLE_LVL);    // geel: zacht -> fel
  float m = constrain((rpm - LED_IDLE_RPM) / (float)LED_BLEND_RPM, 0.0f, 1.0f);   // rood -> geel
  float r = LED_RED_LVL + (lvl - LED_RED_LVL) * m;
  ledRGB((int)r, (int)(lvl * LED_G_RATIO * m), 0);
#else
  ledRG(0, 0);
#endif
}

// ===========================================================================
//  Aanraken kalibreren (lang drukken op de pagina Info)
//  Twee kruisjes aantikken; daarna klopt de aanraking voor dit bordje.
// ===========================================================================
static volatile int calStep = 0;                 // 0 = uit, 1..3 = kruisje
static int32_t  calRawX[3], calRawY[3];
static bool     calValid = false, calSwap = false;  // swap: de assen van het aanraakscherm zijn verwisseld
static float    cAx = 0, cBx = 0, cAy = 0, cBy = 0;
static uint8_t  calRot = 1;
static const int CAL_T[3][2] = {{32, 40}, {288, 40}, {288, 208}};
void calLoad() {
  calValid = prefs.getBool("calok", false);
  if (!calValid) return;
  cAx = prefs.getFloat("cax", 0); cBx = prefs.getFloat("cbx", 0);
  cAy = prefs.getFloat("cay", 0); cBy = prefs.getFloat("cby", 0);
  calRot = prefs.getUChar("crot", 1);
  calSwap = prefs.getBool("cswp", false);
  if (cAx == 0 || cAy == 0) calValid = false;
}
void calFinish() {
  // van kruisje 1 naar 2 beweeg je alleen horizontaal: welke ruwe as veranderde het meest?
  calSwap = labs(calRawY[1] - calRawY[0]) > labs(calRawX[1] - calRawX[0]);
  if (calSwap) for (int i = 0; i < 3; i++) { int32_t t = calRawX[i]; calRawX[i] = calRawY[i]; calRawY[i] = t; }
  // kruisje 1 en 3 liggen diagonaal: daarmee schaal en verschuiving per as
  calRawX[1] = calRawX[2]; calRawY[1] = calRawY[2];
  float dxr = calRawX[1] - calRawX[0], dyr = calRawY[1] - calRawY[0];
  if (fabsf(dxr) < 300 || fabsf(dyr) < 300) { LOG(LG("Kalibreren mislukt (te weinig verschil)", "Calibration failed (too little difference)")); return; }
  cAx = (CAL_T[2][0] - CAL_T[0][0]) / dxr; cBx = CAL_T[0][0] - cAx * calRawX[0];
  cAy = (CAL_T[2][1] - CAL_T[0][1]) / dyr; cBy = CAL_T[0][1] - cAy * calRawY[0];
  calRot = screenRot; calValid = true;
  prefs.putFloat("cax", cAx); prefs.putFloat("cbx", cBx);
  prefs.putFloat("cay", cAy); prefs.putFloat("cby", cBy);
  prefs.putUChar("crot", calRot); prefs.putBool("cswp", calSwap); prefs.putBool("calok", true);
  LOG(LG("Aanraken gekalibreerd", "Touch calibrated"));
}
void drawCal() {
  drawHeader(LG("Aanraken kalibreren", "Calibrate touch"));
  int i = calStep - 1;
  if (i < 0 || i > 2) return;
  int x = CAL_T[i][0], y = CAL_T[i][1];
  cv.drawFastHLine(x - 14, YY(y), 29, C_WHITE);
  cv.drawFastVLine(x, YY(y - 14), 29, C_WHITE);
  cv.drawCircle(x, YY(y), 8, C_HONDA);
  centerText(LG("Tik precies op het kruisje (", "Tap exactly on the cross (") + String(calStep) + LG(" van 3)", " of 3)"), 120, F_B9, C_TEXT);
  centerText(LG("gebruik een nagel of pen", "use a fingernail or stylus"), 145, F_9, C_GREY);
}

void render() {
  LOCK();
  if (!pages.empty()) {
    const Page& pg = pages[pageIdx];
    switch (pg.type) {
      case P_DASH: {
        static void (*const DASH_FN[N_DASH])() = {drawDash, drawS2k, drawEk9, drawFd2, drawEj9, drawNsx, drawHrv,
                                                  drawDc2, drawCrx, drawFl5};
        curDraw = DASH_FN[dashStyle < N_DASH ? dashStyle : 1];
        rfOwnBg = dashStyle != 0;                 // deze dashboards vullen zelf de achtergrond
        break;
      }
      case P_BATT:   curDraw = drawBatt; break;
      case P_REPLAY: curDraw = drawReplay; break;
      case P_FUEL:    curDraw = drawFuel; break;
      case P_LAMBDA:  curDraw = drawLambda; break;
      case P_SERVICE: curDraw = drawService; break;
      case P_FREEZE:  curDraw = drawFreeze; break;
      case P_READY:   curDraw = drawReady; break;
      case P_TRIP: curDraw = drawTrip; break;
      case P_SET:  curDraw = drawSettings; break;
      case P_LIST: curPage = &pg; curDraw = drawListCur; break;
      case P_MAX:  curDraw = drawMax; break;
      case P_ACCEL: curDraw = drawAccel; break;
      case P_DRAG:  curDraw = drawDrag; break;
      case P_DYNO:  curDraw = drawDyno; break;
      case P_DTC:  curDraw = drawDtc; break;
      case P_INFO: curDraw = drawInfo; break;
      default:     curDraw = drawConn; break;
    }
    if (calStep > 0) { curDraw = drawCal; rfOwnBg = false; }
    bool blink = shiftNow && (millis() / 110) % 2 == 0;
    frameMs = millis();
    rfKey = 0;
    if (pg.type == P_DASH && calStep == 0 && dashStyle >= 2 && dashStyle <= 7) {      // EK9, FD2, EJ9, NSX, HR-V, DC2
      uint32_t k = dashStyle + 1;
      for (int v : {(int)setRedZone, (int)(setHotTemp * 10), (int)setLang}) k = k * 16777619u ^ (uint32_t)v;
      rfKey = (k << 2) | 2 | (shiftNow && (frameMs / 110) % 2 == 0 ? 1 : 0);
    }
    sweepTick();
    peakTick();
    needleTick();
    rfToast = frameMs < toastUntil;
    rfNav = navAlpha() > 0.02f && calStep == 0;
    static uint32_t rowKey = 0xFFFFFFFF;
    uint32_t rk = pageIdx | (uint32_t)(uint8_t)setGroup << 8 | (elmReady ? 1u << 16 : 0) | (uint32_t)pages.size() << 17;
    if (rk != rowKey) {                                  // nieuwe pagina: eerst meten hoe groot de namen kunnen
      rowKey = rk; rowLvl = rowNeed = 0;
      if (pg.type != P_DASH) { curY0 = 0; curBuf = (uint16_t*)cv.getBuffer(); curDraw(); }
    }
    rowLvl = rowNeed;
    uint32_t t0 = millis();
    // "SHIFT!" alleen op het klassieke dashboard (de andere flitsen zelf), niet in de menu's
    renderFrame(curDraw, blink && pg.type == P_DASH && dashStyle == 0 && calStep == 0);
    frameTook = millis() - t0;
    rfOwnBg = false; rfKey = 0;
    if (quietBoot) ledRGB(0, 0, 0); else updateLed(blink);
  }
  UNLOCK();
}

// ===========================================================================
//  Aanraken
// ===========================================================================
static bool evTap = false, evLong = false;
static int  evX = 0, evY = 0;

// ---- XPT2046 via software-SPI: zelfde metingen als de XPT2046_Touchscreen-bibliotheek
#if BOARD_S3
// FT6336 (capacitief): geeft meteen schermcoordinaten in de huidige stand, kalibreren is niet nodig
void tsBegin() {}
bool tsRead(int16_t& x, int16_t& y, int16_t& z) {
  int32_t tx, ty;
  if (!lcd.getTouch(&tx, &ty)) return false;
  x = tx; y = ty; z = 4095;
  return true;
}
#else
uint32_t tsXfer(uint32_t out, int bits) {
  uint32_t in = 0;
  for (int i = bits - 1; i >= 0; i--) {
    digitalWrite(PIN_T_MOSI, (out >> i) & 1);
    delayMicroseconds(1);
    digitalWrite(PIN_T_CLK, HIGH);
    delayMicroseconds(1);
    in = (in << 1) | (digitalRead(PIN_T_MISO) ? 1 : 0);
    digitalWrite(PIN_T_CLK, LOW);
  }
  return in;
}
static int16_t besttwoavg(int16_t x, int16_t y, int16_t z) {
  int16_t da = abs(x - y), db = abs(x - z), dc = abs(z - y);
  if (da <= db && da <= dc) return (x + y) >> 1;
  if (db <= da && db <= dc) return (x + z) >> 1;
  return (y + z) >> 1;
}
void tsBegin() {
  pinMode(PIN_T_CLK, OUTPUT); digitalWrite(PIN_T_CLK, LOW);
  pinMode(PIN_T_MOSI, OUTPUT);
  pinMode(PIN_T_MISO, INPUT);
  pinMode(PIN_T_CS, OUTPUT); digitalWrite(PIN_T_CS, HIGH);
}
bool tsRead(int16_t& x, int16_t& y, int16_t& z) {
  int16_t d[6] = {0, 0, 0, 0, 0, 0};
  digitalWrite(PIN_T_CS, LOW);
  tsXfer(0xB1, 8);
  int16_t z1 = tsXfer(0xC1, 16) >> 3;
  int zz = z1 + 4095;
  int16_t z2 = tsXfer(0x91, 16) >> 3;
  zz -= z2;
  if (zz >= 300) {
    tsXfer(0x91, 16);                                  // eerste meting is altijd onrustig
    d[0] = tsXfer(0xD1, 16) >> 3;
    d[1] = tsXfer(0x91, 16) >> 3;
    d[2] = tsXfer(0xD1, 16) >> 3;
    d[3] = tsXfer(0x91, 16) >> 3;
  }
  d[4] = tsXfer(0xD0, 16) >> 3;
  d[5] = tsXfer(0, 16) >> 3;
  digitalWrite(PIN_T_CS, HIGH);
  z = zz < 0 ? 0 : zz;
  if (zz < 300) return false;
  x = besttwoavg(d[0], d[2], d[4]);
  y = besttwoavg(d[1], d[3], d[5]);
  return true;
}
#endif

void pollTouch() {
  static bool down = false, longDone = false;
  static uint32_t t0 = 0, lastSeen = 0;
  static int tx = 0, ty = 0;
  bool now = false;
  int16_t rx, ry, rz;
  static int32_t sumX = 0, sumY = 0, sumN = 0;
  if (tsRead(rx, ry, rz)) {
    if (rz >= TOUCH_MIN_Z) {
      now = true;
      int x, y;
      if (BOARD_S3) { x = rx; y = ry; }
      else if (calValid) {                              // eigen kalibratie van dit bordje
        int ax = calSwap ? ry : rx, ay = calSwap ? rx : ry;
        x = (int)(cAx * ax + cBx); y = (int)(cAy * ay + cBy);
        if (screenRot != calRot) { x = W - x; y = H - y; }
      } else {
        x = map(rx, TS_MINX, TS_MAXX, 0, W);
        y = map(ry, TS_MINY, TS_MAXY, 0, H);
        bool fx = TOUCH_FLIP_X, fy = TOUCH_FLIP_Y;
        if (screenRot != 1) { fx = !fx; fy = !fy; }     // 180 graden gedraaid
        if (fx) x = W - x;
        if (fy) y = H - y;
      }
      tx = constrain(x, 0, W - 1); ty = constrain(y, 0, H - 1);
      if (calStep > 0) { sumX += rx; sumY += ry; sumN++; }
      lastSeen = millis();
    }
  }
  static bool calWas = false, calWait = false;          // net begonnen: eerst de vinger laten loslaten
  if (calStep > 0 && !calWas) calWait = true;           // (anders telt het lang drukken zelf als kruisje 1)
  calWas = calStep > 0;
  if (calStep > 0 && calWait) {
    if (!now && millis() - lastSeen > 150) { calWait = false; down = false; }
    evTap = evLong = false;
    return;
  }
  if (calStep > 0) {                                    // kalibreren: geen gewone tikken
    if (now && !down) { down = true; t0 = millis(); sumX = sumY = sumN = 0; }
    else if (down && !now && millis() - lastSeen > 60) {
      down = false;
      if (sumN >= 3) {
        int i = calStep - 1;
        calRawX[i] = sumX / sumN; calRawY[i] = sumY / sumN;
        if (calStep < 3) calStep = calStep + 1;
        else { calStep = 0; calFinish(); }
        lastDraw = 0;
      }
    }
    evTap = evLong = false;
    return;
  }
  if (now && !down) { down = true; longDone = false; t0 = millis(); }
  else if (down && now) {
    if (!longDone && millis() - t0 > 700) { longDone = true; evLong = true; evX = tx; evY = ty; }
  } else if (down && !now && millis() - lastSeen > 60) {        // pas loslaten na 60 ms zonder contact
    down = false;
    if (!longDone && lastSeen - t0 >= (BOARD_S3 ? 0 : 20)) { evTap = true; evX = tx; evY = ty; }
  }
}

void saveAndRestart() {
  restartReq = true;
}

void handleEvents() {
  if (pages.empty()) return;
  PageType t = pages[pageIdx].type;
  if (evTap) {
    evTap = false;
    if (dtcConfirm) { dtcConfirm = false; lastDraw = 0; return; }
    if (t == P_CONN && evY >= (BOARD_S3 ? BTN_Y2 : BTN_Y1) - 4) {                     // knoppen
      int row = (BOARD_S3 || evY >= BTN_Y2 - 2) ? 1 : 0;
      int col = evX < 106 ? 0 : (evX < 211 ? 1 : 2);
      if (row == 0 && col == 0) {                                // volgende PIN
        int n = sizeof(PIN_CHOICES) / sizeof(PIN_CHOICES[0]), cur = -1;
        for (int i = 0; i < n; i++) if (cfgPin == PIN_CHOICES[i]) cur = i;
        prefs.putString("pinf", PIN_CHOICES[(cur + 1) % n]);      // voor elke dongle, tot het verbinden lukt
        prefs.putBool("ssp", false);
        prefs.remove("try");
        saveAndRestart();
      } else if (row == 0 && col == 1) {                         // SSP aan/uit
        prefs.putBool("ssp", !cfgSsp);
        prefs.remove("try");
        saveAndRestart();
      } else if (row == 0) {
        bondClearReq = true;                                     // koppeling wissen
      } else if (col == 0) {
        scanReq = true;                                          // scannen
      } else if (col == 1) {                                     // Auto / Klassiek / BLE
        prefs.putUChar("btmode", BOARD_S3 ? (cfgMode + 1) % 3 : (cfgMode ? 0 : 1));
        saveAndRestart();
      } else {                                                   // 180 graden draaien
        screenRot = (screenRot == 1) ? 3 : 1;
        prefs.putUChar("rot", screenRot);
        lcd.setRotation(screenRot);
        lastFullPush = 0;
      }
      lastDraw = 0;
      return;
    }
    if (t == P_REPLAY && evY >= RPB_Y - 4 && evX >= 56 && evX <= 264) {   // ouder / nieuwer
      int ni = rpFileIdx + (evX < 160 ? 1 : -1);
      if (ni >= 0 && (rpFileCount == 0 || ni < rpFileCount)) replayRequest(ni);
      lastDraw = 0;
      return;
    }
    if (t == P_FUEL && evY >= FUEL_BY - 4) {                 // getankte liters
      float cur = fuelEntry > 0 ? fuelEntry : roundf((float)tankFuelL * 10) / 10;
      if (evX < 58)       fuelEntry = fmaxf(cur - 0.1f, 0.1f);
      else if (evX > 262) fuelEntry = cur + 0.1f;
      else                fuelCalibrate();
      lastDraw = 0;
      return;
    }
    if (t == P_SERVICE) {
      if (evY >= SVC_BY - 4) {
        if (evX < 106)      svcSet(svcSel, svcDone[svcSel] - 500);   // 500 km minder over
        else if (evX > 214) svcSet(svcSel, svcDone[svcSel] + 500);   // 500 km meer over
        else if (millis() < svcConfirmUntil) { svcSet(svcSel, kmNow()); svcConfirmUntil = 0; }
        else svcConfirmUntil = millis() + 3000;
        lastDraw = 0;
        return;
      }
      int row = (evY - SVC_Y0) / SVC_RH;
      if (evY >= SVC_Y0 && row >= 0 && row < 4) { svcSel = row; svcConfirmUntil = 0; lastDraw = 0; return; }
    }
    if (t == P_SET) {                                          // instellingenpagina
      int n = pages.size();
      if (setGroup < 0 && !(navAlpha() > 0.02f && evY < 46 && (evX < 68 || evX > W - 68))) {      // menu
        int g = menuGroup(evX, evY);
        if (g >= 0) { setGroup = g; lastDraw = 0; return; }
      }
      int idx[6]; int cnt = groupItems(idx);
      int rowsEnd = SET_Y0 + cnt * SET_RH;
      // bladeren: de kopbalk, de zwevende pijlen (die steken over de eerste regel heen) en elke lege plek op de pagina
      bool onArrow = navAlpha() > 0.02f && evY < 46 && (evX < 68 || evX > W - 68);
      bool onRow = evY >= SET_Y0 && evY < rowsEnd && (evX >= 220 || setGroup == 3);   // knoppen; bij Versnellingen de hele regel
      if (evY < SET_Y0 || onArrow || setGroup < 0 || (!onRow && evY < SET_BY - 10)) {
        pageIdx = evX < W / 2 ? (pageIdx + n - 1) % n : (pageIdx + 1) % n; rr = 0;
        navShow(evX < W / 2 ? -1 : 1);
      } else if (evY >= SET_BY - 10) {
        setGroup = evX < 107 ? -1 : nextGroup(setGroup);        // onderbalk: menu of volgende groep
      } else {
        int row = (evY - SET_Y0) / SET_RH;
        if (row >= 0 && row < cnt) {
          Setting& st = SETTINGS[idx[row]];
          if (evX >= 272)      settingSet(idx[row], *st.v + st.step);
          else if (evX >= 224) settingSet(idx[row], *st.v - st.step);
          else if (setGroup == 3 && gearRatio > 0) settingSet(idx[row], gearRatio);   // gemeten waarde
        }
      }
      lastDraw = 0;
      return;
    }
    int n = pages.size();
    pageIdx = (evX >= W / 2) ? (pageIdx + 1) % n : (pageIdx + n - 1) % n;
    navShow(evX >= W / 2 ? 1 : -1);                             // knoppen even laten zien
    if (pages[pageIdx].type == P_SET) setGroup = -1;            // altijd met het menu beginnen
    if (pages[pageIdx].type == P_REPLAY && (rpState == 0 || rpState == 3)) replayRequest(0);   // nieuwste rit laden
    rr = 0;
    if (pages[pageIdx].type == P_DTC) { dtcNeedRead = true; dtcMsg = ""; }
    if (pages[pageIdx].type == P_FREEZE) { frzState = 0; frzNeedRead = true; }
    if (pages[pageIdx].type == P_READY) { rdyValid = false; rdyT = 0; }
    lastDraw = 0;
  }
  if (evLong) {
    evLong = false;
    if (t == P_DTC) {
      if (elmReady) {
        if (dtcConfirm) { dtcConfirm = false; clearReq = true; }
        else dtcConfirm = true;
      }
    } else if (t == P_SET) {
      if (setGroup >= 0 && evY >= SET_BY - 8) {                 // 2x lang op de onderbalk = standaard
        static uint32_t sure = 0;
        if (sure && millis() - sure < 6000) { sure = 0; settingsDefaults(); toastText = LG("Alles op standaard", "Defaults restored"); toastUntil = millis() + 1500; }
        else { sure = millis(); toastText = LG("Nog eens lang = standaard", "Long press again = defaults"); toastUntil = sure + 2500; }
      }
      else {
        int idx[6]; int cnt = groupItems(idx);
        int row = (evY - SET_Y0) / SET_RH;
        if (evY < SET_BY - 8 && row >= 0 && row < cnt && evX >= 224) {     // lang op - of + = 10 stappen
          Setting& st = SETTINGS[idx[row]];
          settingSet(idx[row], *st.v + (evX >= 272 ? 10 : -10) * st.step);
        }
      }
    } else if (t == P_BATT) {
      for (int i = 0; i < 5; i++) { crankHist[i] = 0; char k[6]; sprintf(k, "crk%d", i); prefs.remove(k); }
      crankMin = crankRest = 0; prefs.remove("crkmin"); prefs.remove("crkrest");
    } else if (t == P_REPLAY) {
      replayRequest(0);                                          // opnieuw laden (nieuwste rit)
    } else if (t == P_FREEZE) {
      frzState = 0; frzNeedRead = true;                          // opnieuw lezen
    } else if (t == P_INFO) {
      if (!BOARD_S3) calStep = 1;                                // aanraken kalibreren
    } else if (t == P_FUEL) {
      if (evY >= FUEL_BY - 4 && (evX < 58 || evX > 262)) {       // lang op - of + = 1 liter
        float cur = fuelEntry > 0 ? fuelEntry : roundf((float)tankFuelL * 10) / 10;
        fuelEntry = fmaxf(cur + (evX > 262 ? 1.0f : -1.0f), 0.1f);
      } else fuelNewTank();                                      // lang drukken = nieuwe tank, zonder bijstellen
    } else if (t == P_SERVICE) {
      if (evY >= SVC_BY - 4 && (evX < 106 || evX > 214))         // lang op -/+ = 5000 km
        svcSet(svcSel, svcDone[svcSel] + (evX > 214 ? 5000 : -5000));
    } else if (t == P_TRIP) {
      tripReset(); resetMax();
    } else if (t == P_ACCEL) {
      accBest = 0; accNewBest = false; accState = ACC_WAIT;
      acc2Best = 0; acc2NewBest = false; acc2State = A2_WAIT;
      acc3Best = 0; acc3NewBest = false; acc3State = A3_WAIT;
      prefs.remove("best100"); prefs.remove("best80"); prefs.remove("best200");
    } else if (t == P_DRAG) {
      dragResetBest();
    } else if (t == P_DYNO) {
      if (dyState == 2) dynoSaveRef();                           // lang = bewaren als referentie
    } else if (t == P_MAX) {
      resetMax();
    } else if (t == P_DASH) {                                    // dashboardstijl wisselen
      static const uint8_t ORDER[N_DASH] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 0};   // S2000 ... CRX, FL5, klassiek
      int oi = 0; for (int i = 0; i < N_DASH; i++) if (ORDER[i] == dashStyle) oi = i;
      dashStyle = ORDER[(oi + 1) % N_DASH];
      toastText = tr(DASH_NAMES[dashStyle]); toastUntil = millis() + 1300;
      prefs.putUChar("dashstijl", dashStyle);
    } else if (t != P_CONN) { pageIdx = 0; rr = 0; }
    lastDraw = 0;
  }
}

// ===========================================================================
#if TFT_PANEL != 1 && TFT_PANEL != 2
// ---- schermchip uitlezen via losse pinnen (vóór lcd.init)
static uint32_t tftReadReg(uint8_t cmd, int bits) {
  pinMode(PIN_TFT_CS, OUTPUT); pinMode(PIN_TFT_DC, OUTPUT);
  pinMode(PIN_TFT_SCLK, OUTPUT); pinMode(PIN_TFT_MOSI, OUTPUT); pinMode(PIN_TFT_MISO, INPUT_PULLUP);
  digitalWrite(PIN_TFT_CS, HIGH); digitalWrite(PIN_TFT_SCLK, LOW); delayMicroseconds(10);
  digitalWrite(PIN_TFT_DC, LOW); digitalWrite(PIN_TFT_CS, LOW); delayMicroseconds(2);
  for (int i = 7; i >= 0; i--) {
    digitalWrite(PIN_TFT_MOSI, (cmd >> i) & 1); delayMicroseconds(2);
    digitalWrite(PIN_TFT_SCLK, HIGH); delayMicroseconds(2);
    digitalWrite(PIN_TFT_SCLK, LOW);
  }
  digitalWrite(PIN_TFT_DC, HIGH); delayMicroseconds(2);
  uint32_t v = 0;
  for (int i = 0; i < bits; i++) {
    digitalWrite(PIN_TFT_SCLK, HIGH); delayMicroseconds(2);
    v = (v << 1) | (digitalRead(PIN_TFT_MISO) ? 1 : 0);
    digitalWrite(PIN_TFT_SCLK, LOW); delayMicroseconds(2);
  }
  digitalWrite(PIN_TFT_CS, HIGH);
  return v;
}
#endif
void tftDetect() {
#if TFT_PANEL == 2
  lcd.useIli9341();
  Serial.println(LG("Scherm: ILI9341 (vast ingesteld)", "Display: ILI9341 (fixed)"));
#elif TFT_PANEL == 1
  Serial.println(LG("Scherm: ST7789 (vast ingesteld)", "Display: ST7789 (fixed)"));
#else
  uint32_t d3 = tftReadReg(0xD3, 32);        // ILI9341: dummy, 00, 93, 41
  uint32_t id = tftReadReg(0x04, 25) & 0xFFFFFF;   // ST7789: 1 dummybit, dan 85 85 52
  Serial.printf(LG("Scherm-ID: D3=%08X 04=%06X\n", "Display ID: D3=%08X 04=%06X\n"), (unsigned)d3, (unsigned)id);
  if ((d3 & 0xFFFF) == 0x9341) { lcd.useIli9341(); Serial.println(LG("Scherm: ILI9341", "Display: ILI9341")); }
  else Serial.println(LG("Scherm: ST7789", "Display: ST7789"));
#endif
}

// ---- gauge sweep: zoals een echte Honda bij contact aan. Wijzers vloeiend naar het
//      maximum en terug, alle waarschuwingslampjes en de schakellamp even aan.
//      De OBD-taak maakt intussen al verbinding met de CHX.
void gaugeSweep() {
  static const uint16_t SW_PIDS[] = {0x0C, 0x0D, 0x05, 0x11, 0x0F, PSEUDO_VBAT};
  const float kUp = 750, kHold = 250, kDown = 800;         // ms
  sweepActive = true;
  LOCK(); elmReady = true; UNLOCK();
  uint32_t t0 = millis();
  for (;;) {
    float e = millis() - t0, f;
    if (e < kUp)                       f = 0.5f - 0.5f * cosf(PI * e / kUp);
    else if (e < kUp + kHold)          f = 1;
    else if (e < kUp + kHold + kDown)  f = 0.5f + 0.5f * cosf(PI * (e - kUp - kHold) / kDown);
    else break;
    LOCK();
    gswRpm = f * RPM_MAX; gswSpd = f * 240; gswTmp = 40 + f * 80;
    vals[0x0C] = gswRpm; vals[0x0D] = gswSpd; vals[0x05] = gswTmp;
    vals[0x11] = f * 100; vals[0x0F] = -10 + f * 80; vals[PSEUDO_VBAT] = 10 + f * 6;
    uint32_t now = millis();
    for (uint16_t p : SW_PIDS) valTime[p] = now;
    milOn = true;
    shiftNow = (e >= kUp && e < kUp + kHold);                // schakellamp even mee
    UNLOCK();
    render();
  }
  LOCK();
  for (uint16_t p : SW_PIDS) { valTime[p] = 0; vals[p] = 0; }
  elmReady = false; milOn = false; shiftNow = false; peakRpm = 0;
  smRpm.init = smSpd.init = smTmp.init = false;
  UNLOCK();
  sweepActive = false;
  if (linkUp()) lastConnTry = 0;                         // al verbonden: meteen de ECU aanspreken
  lastDraw = 0;
}

void setup() {
  Serial.begin(115200);
#if BOARD_S3
  Serial.setTxTimeoutMs(0);                           // zonder computer aan de USB nooit op het logboek wachten
  heap_caps_malloc_extmem_enable(65536);              // tekendata in het snelle interne geheugen houden
#endif
  delay(200);
  Serial.printf(LG("\n=== Honda OBD CYD === vrij geheugen bij start: %u\n", "\n=== HondaOBD Dash === free heap at boot: %u\n"), (unsigned)ESP.getFreeHeap());
  mtx = xSemaphoreCreateRecursiveMutex();
  logMtx = xSemaphoreCreateMutex();
  gpio_deep_sleep_hold_dis();                         // pinnen weer vrijgeven na het slapen
  gpio_hold_dis((gpio_num_t)PIN_TFT_BL);
#if BOARD_S3
  gpio_hold_dis((gpio_num_t)PIN_AMP_EN); gpio_hold_dis((gpio_num_t)PIN_T_RST);
  rtc_gpio_deinit((gpio_num_t)PIN_T_IRQ);
#else
  gpio_hold_dis((gpio_num_t)PIN_LED_R); gpio_hold_dis((gpio_num_t)PIN_LED_G); gpio_hold_dis((gpio_num_t)PIN_LED_B);
#endif
  quietBoot = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
  if (quietBoot) Serial.println(LG("Wakker door de wekker: stil kijken of de motor draait", "Woken by timer: silently checking the engine"));
  ledBegin();
  ledRGB(0, 0, 0);

  prefs.begin("hondacyd", false);
  setLang = prefs.getFloat("lang", 0);                // vóór de eerste tekst op het scherm
  connStatus = LG("Opstarten...", "Starting...");
  screenRot = prefs.getUChar("rot", SCREEN_ROT);
  dashStyle = prefs.getUChar("dashstijl", 1);
  if (dashStyle >= N_DASH) dashStyle = 1;
  if (screenRot != 1 && screenRot != 3) screenRot = SCREEN_ROT;
  tftDetect();
  lcd.init();
  lcd.setRotation(screenRot);
  lcd.setBrightness(0);
  sprA.setColorDepth(16);
  sprB.setColorDepth(16);
  curSpr = &sprA;
  if (!sprA.createSprite(W, BAND)) Serial.println(LG("FOUT: geen geheugen voor tekenstrook", "ERROR: no memory for the draw buffer"));
  s2kInit();
  ekGlyphInit();                                      // zachte cijfers voor de EK9-klokken
  Serial.printf(LG("Vrij geheugen na scherm: %u (grootste blok %u)\n", "Free heap after display: %u (largest block %u)\n"), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  buildGradient();
#if BOARD_S3
  for (auto& p : layBuf) p = (uint16_t*)heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);   // geen PSRAM: dan gewoon alles tekenen
#endif

#if BOARD_S3
  Serial.printf(LG("Speaker: %s\n", "Speaker: %s\n"), beepBegin(TOUCH_I2C) ? "ok" : LG("FOUT (codec antwoordt niet)", "ERROR (codec does not answer)"));
#endif
  tsBegin();
#if !BOARD_S3
  analogSetPinAttenuation(PIN_LDR, ADC_0db);          // lichtsensor gevoeliger maken
#endif
  accBest = prefs.getFloat("best100", 0);
  acc2Best = prefs.getFloat("best80", 0);
  acc3Best = prefs.getFloat("best200", 0);
  for (int i = 0; i < 3; i++) drBest[i] = prefs.getFloat(DR_KEY[i], 0);
  dynoLoad();
  totKm = prefs.getFloat("totkm", 0);
  crankLoad();
  settingsLoad();
  fuelLoad();
  svcLoad();
  calLoad();

  dimPrime();                                         // lichtsensor meten voor het infaden
  bootMsg = BOARD_S3 ? LG("Starten...", "Starting...") : LG("Bluetooth starten...", "Starting Bluetooth...");
  bootProg = 0.05f;
  renderFrame(drawSplash, false);                     // beeld klaarzetten, verlichting nog uit

  // Bluetooth eerst, terwijl de achtergrondverlichting nog UIT is: bij het starten
  // kalibreert de radio zich en trekt hij kort veel stroom. Op een zwakke voeding zakt
  // de verlichting dan even in; zo valt dat in het donker en zie je het niet.
  Serial.println(LG("Bluetooth starten...", "Starting Bluetooth..."));
  linkBegin();
  Serial.printf(LG("Vrij geheugen na Bluetooth: %u (grootste blok %u)\n", "Free heap after Bluetooth: %u (largest block %u)\n"), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  delay(150);                                         // spanning laten herstellen

  if (!quietBoot) for (int b = 0; b <= blTarget; b += 5) { lcd.setBrightness(b); delay(12); }
  blNow = quietBoot ? 0 : blTarget;
  lcd.setBrightness(blNow);
  if (!BOARD_S3) bootStep(0.35f, LG("Bluetooth klaar", "Bluetooth ready"));
  bootStep(0.45f, LG("SD-kaart controleren...", "Checking SD card..."));
#if USE_SD
  Serial.println(LG("SD-kaart starten...", "Starting SD card...")); Serial.flush();
  sdBegin();                                          // formatteert nooit zelf
  Serial.printf("SD: %s\n", sdOk ? "ok" : LG("geen kaart", "no card")); Serial.flush();
#endif
  Serial.printf(LG("Vrij geheugen na SD: %u\n", "Free heap after SD: %u\n"), (unsigned)ESP.getFreeHeap());
  bootStep(0.70f, sdOk ? LG("SD-kaart ok", "SD card ok") : LG("Geen SD-kaart", "No SD card"));
  // Nodig: tweede strook (15 KB) + stack hulptaak (7 KB), en daarna nog minstens 40 KB
  // voor Bluetooth (de crash eerder gebeurde pas onder de ~22 KB).
  const uint32_t needDual = 40000 + W * BAND * 2 + 7168;
  Serial.printf(LG("Nodig voor 2 cores: %u, vrij: %u\n", "Needed for 2 cores: %u, free: %u\n"), (unsigned)needDual, (unsigned)ESP.getFreeHeap());
  if (DUAL_CORE && ESP.getFreeHeap() > needDual && ESP.getMaxAllocHeap() > W * BAND * 2 + 2048 && sprB.createSprite(W, BAND)) {
    rfGo = xSemaphoreCreateBinary();
    rfDone = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(renderWorker, "render", 7168, nullptr, 1, nullptr, 0);   // lager dan OBD
    Serial.println(LG("Tekenen over 2 cores", "Drawing on 2 cores"));
  } else Serial.println(LG("Tekenen op 1 core (geheugen nodig voor Bluetooth)", "Drawing on 1 core (memory needed for Bluetooth)"));
  Serial.printf(LG("Vrij geheugen klaar: %u (grootste blok %u)\n", "Free heap ready: %u (largest block %u)\n"), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  bootStep(0.92f, LG("Dashboard voorbereiden...", "Preparing dashboard..."));
  LOCK(); goOffline(); UNLOCK();
  bootStep(1.0f, LG("Klaar", "Ready"));
  delay(400);

  if (svcBootWarning()) { toastText = svcToast; toastUntil = millis() + 5000; }   // onderhoud bijna nodig
  if (!BOARD_S3) { int16_t rx, ry, rz;                 // scherm ingedrukt tijdens opstarten = kalibreren
    if (tsRead(rx, ry, rz) && rz >= TOUCH_MIN_Z) {
      uint32_t w0 = millis();                          // eerst loslaten, dan pas het eerste kruisje
      while (millis() - w0 < 10000 && tsRead(rx, ry, rz) && rz >= TOUCH_MIN_Z) delay(20);
      delay(150);
      calStep = 1; LOG(LG("Aanraken kalibreren", "Calibrate touch"));
    } }
  render();
  bool doSweep = !quietBoot && setSweep > 0.5f && calStep == 0 && !pages.empty() && pages[pageIdx].type == P_DASH;
  if (doSweep) sweepActive = true;                     // vóór de OBD-taak: die wacht dan met de ECU
  vTaskPrioritySet(NULL, 2);
  xTaskCreatePinnedToCore(obdTask, "obd", 8192, nullptr, 3, nullptr, 0);         // OBD gaat voor tekenen
#if USE_SD
  xTaskCreatePinnedToCore(sdTask, "sd", 4096, nullptr, 1, nullptr, 0);            // kaart erin/eruit
#endif
  if (doSweep) gaugeSweep();
}

// ---- automatisch slapen
//  Na "Slapen na" minuten zonder draaiende motor of aanraking gaat de CYD in diepe
//  slaap. Hij wordt wakker door aanraken, of elke "Wekcontrole" seconden door een
//  wekker: dan blijft het scherm uit, maakt hij verbinding met de CHX en kijkt hij of
//  de motor draait (toeren, of accuspanning boven "Motor draait vanaf"). Zo ja: scherm
//  aan. Zo nee: meteen weer slapen.
#define QUIET_MAX_MS   40000      // stille controle duurt maximaal zo lang
#define QUIET_READY_MS 6000       // na verbinden zo lang meten voor de beslissing
#define SLEEP_WARN_MS  10000      // zo lang van tevoren waarschuwen
static uint32_t sleepActive = 0, quietReadyT = 0;
static char sleepMsg[48];

bool motorRuns() {
  if (!elmReady) return false;
  if (fresh(0x0C, 3000) && vals[0x0C] > 300) return true;
  return fresh(PSEUDO_VBAT, 6000) && vals[PSEUDO_VBAT] >= setWakeV;   // dynamo laadt
}

void goSleep(bool fade) {
  LOG(LG("Slapen (wekcontrole elke %d s)", "Sleeping (wake check every %d s)"), (int)setWakeSec);
  if (logOn) {                                         // de OBD-taak schrijft: laat die het bestand sluiten
    logStop = true;
    for (int i = 0; i < 300 && logStop; i++) delay(10);
  }
  totKm += totKmUnsaved; totKmUnsaved = 0;             // ook de laatste (halve) kilometer bewaren
  prefs.putFloat("totkm", totKm);
  if (fade) for (int b = blNow; b > 0; b -= 4) { lcd.setBrightness(b); delay(8); }
  lcd.setBrightness(0);
  lcd.sleep();                                         // scherm zelf ook in slaapstand
  ledRGB(0, 0, 0);
#if !BOARD_S3 && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(PIN_LED_R); ledcDetach(PIN_LED_G); ledcDetach(PIN_LED_B);
#endif
  // pinnen vasthouden tijdens het slapen: verlichting uit, ledje uit (actief laag)
  pinMode(PIN_TFT_BL, OUTPUT); digitalWrite(PIN_TFT_BL, LOW);
#if BOARD_S3
  pinMode(PIN_AMP_EN, OUTPUT); digitalWrite(PIN_AMP_EN, HIGH);   // versterker uit
  pinMode(PIN_T_RST, OUTPUT); digitalWrite(PIN_T_RST, HIGH);     // touch niet in reset: die moet kunnen wekken
  gpio_hold_en((gpio_num_t)PIN_AMP_EN); gpio_hold_en((gpio_num_t)PIN_T_RST);
#else
  for (int pin : {PIN_LED_R, PIN_LED_G, PIN_LED_B}) { pinMode(pin, OUTPUT); digitalWrite(pin, HIGH); }
  gpio_hold_en((gpio_num_t)PIN_LED_R); gpio_hold_en((gpio_num_t)PIN_LED_G); gpio_hold_en((gpio_num_t)PIN_LED_B);
#endif
  gpio_hold_en((gpio_num_t)PIN_TFT_BL);
  gpio_deep_sleep_hold_en();
  if (setWakeSec >= 1) esp_sleep_enable_timer_wakeup((uint64_t)setWakeSec * 1000000ULL);
#if BOARD_S3
  rtc_gpio_pullup_en((gpio_num_t)PIN_T_IRQ); rtc_gpio_pulldown_dis((gpio_num_t)PIN_T_IRQ);
#endif
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_T_IRQ, 0);   // aanraken (touch-IRQ wordt laag)
  Serial.flush();
  delay(50);
  esp_deep_sleep_start();
}

// stille controle na het wekken: motor draait of aangeraakt -> scherm aan; anders weer slapen
void quietTick() {
  if (!quietBoot) return;
  if (motorRuns() || evTap || evLong) {
    quietBoot = false; evTap = evLong = false;
    LOG(LG("Wakker: %s", "Awake: %s"), motorRuns() ? LG("motor draait", "engine running") : LG("aangeraakt", "touched"));
    dimPrime();                                        // dimTick fadet de verlichting in
    blNow = 0; lcd.setBrightness(0);
    sleepActive = millis(); lastDraw = 0;
    return;
  }
  if (elmReady) { if (!quietReadyT) quietReadyT = millis(); }
  else quietReadyT = 0;
  if ((quietReadyT && millis() - quietReadyT > QUIET_READY_MS) || millis() > QUIET_MAX_MS) goSleep(false);
}

// gewoon wakker: na "Slapen na" minuten zonder motor of aanraking gaan slapen
void sleepTick() {
  if (quietBoot) return;
  static bool warned = false;
  if (warned && (evTap || evLong)) { evTap = evLong = false; toastUntil = 0; sleepActive = millis(); }   // tik = wakker blijven
  warned = false;
  if (!sleepActive || motorRuns() || evTap || evLong || calStep > 0 || setSleepMin < 0.5f) {
    sleepActive = millis();
    return;
  }
  uint32_t idle = millis() - sleepActive, lim = (uint32_t)(setSleepMin * 60000.0f);
  if (idle >= lim) { goSleep(true); return; }
  if (lim - idle <= SLEEP_WARN_MS) {                    // waarschuwen, tik = wakker blijven
    snprintf(sleepMsg, sizeof(sleepMsg), LG("Slapen over %d s - tik om te blijven", "Sleep in %d s - tap to stay"), (int)((lim - idle + 999) / 1000));
    toastText = sleepMsg; toastUntil = millis() + 300;
    warned = true;
  }
}

// ---- schermbeveiliging: na 10 minuten zonder draaiende motor alleen het logo, gedimd
static uint32_t lastActive = 0;
void saverTick() {
  bool running = elmReady && fresh(0x0C, 3000) && vals[0x0C] > 300;
  if (running || evTap || evLong) {
    if (saverOn) {                                     // wakker worden: aanraking niet doorgeven
      saverOn = false; evTap = evLong = false;
      blNow = BL_SAVER;                                // dimTick fadet vloeiend terug naar normaal
      lastDraw = 0;
    }
    lastActive = millis();
  }
  if (!saverOn && millis() - lastActive > SAVER_MS) {
    saverOn = true;
    lcd.setBrightness(BL_SAVER);
    ledRGB(0, 0, 0);
  }
}
void drawSaver() {
  cv.fillScreen(C_BLACK);
#if HAS_LOGO
  int sc = (LOGO_W <= 150 && LOGO_H <= 85) ? 2 : 1;
  drawLogo((W - LOGO_W * sc) / 2, (H - LOGO_H * sc) / 2, sc);
#else
  centerText("HondaOBD Dash", 128, F_B18, C_HONDA_DK, true);   // zonder logo.h: alleen de naam
#endif
}

void uiTick() {
  static uint32_t rateT = 0, rateN = 0;
  if (millis() - rateT >= 2000) {                      // OBD-metingen per seconde
    obdRate = (obdReads - rateN) * 1000.0f / (millis() - rateT);
    rateN = obdReads; rateT = millis();
    Serial.printf(LG("[snelheid] beeld %u ms, OBD %.1f metingen/s, vrij %u\n", "[speed] frame %u ms, OBD %.1f readings/s, free %u\n"), (unsigned)frameTook, obdRate, (unsigned)ESP.getFreeHeap());
  }
  pollTouch();
  quietTick();
  sleepTick();
  saverTick();
  if (saverOn) {                                       // 1 beeld per seconde is genoeg
    if (millis() - lastDraw >= 1000) { lastDraw = millis(); renderFrame(drawSaver, false); }
    return;
  }
  LOCK(); handleEvents(); UNLOCK();
  if (!pages.empty() && pages[pageIdx].type == P_REPLAY && rpState == 0 && !rpBusy) replayRequest(0);
  if (restartReq) {
    renderFrame(drawRestart, false);
    delay(800);
    ESP.restart();
  }
  if (millis() - lastDraw >= FRAME_MS) { lastDraw = millis(); render(); }
}

// ---------------------------------------------------------------- OBD-taak
static const std::vector<uint16_t> EMPTY_PIDS;
void obdTask(void*) {
  for (;;) {
    if (logStop) { logClose(); logStop = false; }        // we gaan slapen
    if (sweepActive) {                                  // tijdens de gauge sweep alvast verbinden
      if (!linkUp() && (lastConnTry == 0 || millis() - lastConnTry > connInterval)) {
        linkConnect();
        lastConnTry = millis();
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    if (scanReq) {
      scanReq = false;
      LOCK(); goOffline(); UNLOCK();
      doScan();
      continue;
    }
    if (bondClearReq) {
      bondClearReq = false;
      linkDisconnect();
      clearBonds();
      bool needRestart = cfgSsp || cfgPin != DEF_PIN || cfgMode != 0 || forcedPin.length();
      prefs.remove("pin"); prefs.remove("ssp"); prefs.remove("btmode");
      if (needRestart) { LOG(LG("PIN/SSP/modus terug naar standaard", "PIN/SSP/mode back to defaults")); restartReq = true; }
      LOCK(); goOffline(); UNLOCK();
      lastConnTry = 0;
    }

    if (!elmReady) {
      if ((int32_t)(millis() - connHoldUntil) >= 0 &&
          (lastConnTry == 0 || millis() - lastConnTry > connInterval)) {
        if ((linkUp() || linkConnect()) && !sweepActive) elmInit();
        lastConnTry = millis();
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    if (!linkUp()) {
      LOCK(); goOffline(); UNLOCK();
      shiftNow = false; advice = ADV_NONE;
      setConn(LG("Verbinding verloren", "Connection lost"), C_ORANGE);
      LOG(LG("CHX verbinding verloren", "Adapter connection lost"));
      logClose();
      rideEnded = true;
      lastConnTry = millis();
      continue;
    }

    if (rideEnded && !quietBoot) { rideEnded = false; resetMax(); tripReset(); thrIdle = 100; logOpen(); }

    if (clearReq) { clearReq = false; clearDTCs(); continue; }

    // Geen slot nodig: alleen deze taak bouwt de pagina's opnieuw op (buildPages).
    // Zo hoeft de OBD-taak nooit te wachten tot het scherm klaar is met tekenen.
    int pi = pageIdx;
    if (pi >= (int)pages.size()) pi = 0;
    PageType t = pages.empty() ? P_DASH : pages[pi].type;
    const std::vector<uint16_t>& pids = pages.empty() ? EMPTY_PIDS : pages[pi].pids;
    bool needDtc = (t == P_DTC) && dtcNeedRead && !dtcConfirm;
    int idx = rr;

    static uint32_t step = 0;
    // voor het verbruik: ook op andere pagina's af en toe inlaatdruk, luchttemp. en correcties
    uint16_t extra = 0;
    if (t != P_ACCEL && t != P_DRAG && t != P_DYNO && t != P_FUEL && t != P_LAMBDA && fresh(0x0C, 3000) && vals[0x0C] > 400) {
      uint16_t mp = supported[0x10] ? 0x10 : 0x0B;
      if (supported[mp] && step % 5 == 2) extra = mp;
      else if (supported[0x0F] && step % 61 == 30) extra = 0x0F;
      else if (supported[0x07] && step % 47 == 17) extra = 0x07;
      else if (supported[0x06] && step % 13 == 8) extra = 0x06;
    }
    if (needDtc) { dtcNeedRead = false; readDTCs(); }
    else if (t == P_READY && (rdyT == 0 || millis() - rdyT > 4000)) readReadiness();
    else if (t == P_FREEZE && frzNeedRead) { frzNeedRead = false; readFreeze(); }
    else if (extra) { readPid(extra); step++; }
    else if (engineOff()) {
      // motor uit: snel de accuspanning volgen (accutest), af en toe kijken of hij draait
      readPid(step % 3 == 2 ? 0x0C : PSEUDO_VBAT);
      step++;
    }
    else if (t == P_DYNO) {
      // dyno: zo vaak mogelijk het toerental; af en toe gas, en (niet tijdens een meting) de snelheid
      uint16_t p = 0x0C;
      if (dyState == 1) { if (step % 5 == 2 && supported[0x11]) p = 0x11; }
      else if (step % 6 == 3 && supported[0x11]) p = 0x11;
      else if (step % 6 == 5 && supported[0x0D]) p = 0x0D;
      readPid(p);
      step++;
    }
    else if (t == P_DRAG) {
      // sprint over afstand: om en om snelheid en toerental (toeren geeft fijnere snelheid)
      uint16_t p = (step % 2 == 1 && supported[0x0C]) ? 0x0C : 0x0D;
      readPid(p);
      step++;
    }
    else if (t == P_ACCEL) {
      // 0-100: zo vaak mogelijk de snelheid, af en toe toeren en gas
      uint16_t p = (step % 6 == 3 && supported[0x0C]) ? 0x0C : ((step % 12 == 6 && supported[0x11]) ? 0x11 : 0x0D);
      readPid(p);
      step++;
    }
    else if (t == P_CONN || t == P_DTC || t == P_INFO || pids.empty()) {
      // geen lijst: toeren, snelheid en gas blijven lezen (schakellamp, versnelling, logboek)
      uint16_t p = 0x0C;
      if (step % 3 == 1 && supported[0x0D]) p = 0x0D;
      if (step % 3 == 2 && supported[0x11]) p = 0x11;
      if (supported[0x0C]) readPid(p);
      else vTaskDelay(pdMS_TO_TICKS(50));
      step++;
    } else {
      if (t == P_LIST && step % 2 == 1 && supported[0x0C]) readPid(0x0C);
      else if (t == P_LIST && step % 8 == 4 && supported[0x11]) readPid(0x11);
      else { readPid(pids[idx % pids.size()]); rr = idx + 1; }
      step++;
    }
    gearUpdate();
    updateShift();
    dynoTick(t == P_DYNO);
    logTick();
    if (sdGone) { sdGone = false; sdUnmount(LG("kaart verwijderd", "card removed")); }
    if (sdMounted) { sdMounted = false; if (elmReady && !logF) logOpen(); }   // kaart erin tijdens de rit
  }
}

void loop() {
  uiTick();
  dimTick();
  delay(5);
}
