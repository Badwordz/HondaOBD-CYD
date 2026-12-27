#pragma once
#include "Arduino.h"
#define HSPI 2
#define VSPI 3
struct SPIClass { SPIClass(int = 0) {} void begin(int = -1, int = -1, int = -1, int = -1) {} };
