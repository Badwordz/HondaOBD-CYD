#pragma once
// Typen in een eigen bestand, zodat de Arduino IDE er geen last van heeft
// bij het automatisch maken van functie-declaraties.
#include <Arduino.h>
#include <vector>

typedef float (*DecFn)(const uint8_t* d);

struct PidDef {
  uint16_t    pid;
  const char* name;
  const char* unit;    // '*' vooraan = gradenteken
  uint8_t     bytes;   // aantal databytes in het antwoord
  uint8_t     dec;     // decimalen op het scherm
  DecFn       fn;
};

enum PageType { P_DASH, P_LIST, P_MAX, P_TRIP, P_ACCEL, P_BATT, P_REPLAY, P_DTC, P_CONN, P_INFO, P_SET,
                P_FUEL, P_LAMBDA, P_SERVICE, P_FREEZE, P_READY, P_DYNO, P_DRAG };

struct Page {
  PageType type;
  String   title;
  std::vector<uint16_t> pids;
};

// Zachte (anti-aliased) tekst: dekking per pixel, 0..255
struct AAGlyph {
  uint8_t* a = nullptr;
  int16_t  w = 0, h = 0;
};

// Vloeiende wijzer: laatste twee metingen en de getoonde (gedempte) waarde
struct SmoothVal {
  float    last = 0, prev = 0;
  uint32_t lastT = 0, prevT = 0;
  float    shown = 0;
  float    vel = 0;          // snelheid van de wijzer (eenheden per seconde)
  float    interval = 300;   // gemiddelde tijd tussen metingen (ms)
  float    slope = 0;        // gemiddelde stijging per ms (rustiger dan het verschil van 2 metingen)
  bool     init = false;
};
