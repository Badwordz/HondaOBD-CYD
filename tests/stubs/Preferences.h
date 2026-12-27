#pragma once
#include "Arduino.h"
extern std::map<std::string, std::vector<uint8_t>> g_prefs;
struct Preferences {
  bool begin(const char*, bool = false) { return true; }
  size_t putBytes(const char* k, const void* v, size_t n) { g_prefs[k].assign((const uint8_t*)v, (const uint8_t*)v + n); return n; }
  size_t getBytesLength(const char* k) { return g_prefs.count(k) ? g_prefs[k].size() : 0; }
  size_t getBytes(const char* k, void* o, size_t n) { if (!g_prefs.count(k)) return 0; size_t c = std::min(n, g_prefs[k].size()); memcpy(o, g_prefs[k].data(), c); return c; }
  void putBool(const char* k, bool v) { uint8_t b = v; putBytes(k, &b, 1); }
  bool getBool(const char* k, bool d) { uint8_t b; return getBytes(k, &b, 1) ? b : d; }
  void putUChar(const char* k, uint8_t v) { putBytes(k, &v, 1); }
  uint8_t getUChar(const char* k, uint8_t d) { uint8_t b; return getBytes(k, &b, 1) ? b : d; }
  void putString(const char* k, const String& v) { putBytes(k, v.c_str(), v.length()); }
  String getString(const char* k, const char* d) { if (!g_prefs.count(k)) return String(d); auto& v = g_prefs[k]; return String(std::string((const char*)v.data(), v.size())); }
  void putFloat(const char* k, float v) { putBytes(k, &v, 4); } float getFloat(const char* k, float d) { float b; return getBytes(k, &b, 4) ? b : d; }
  void putInt(const char* k, int v) { putBytes(k, &v, 4); } int getInt(const char* k, int d) { int b; return getBytes(k, &b, 4) ? b : d; }
  void putUShort(const char* k, uint16_t v) { putBytes(k, &v, 2); } uint16_t getUShort(const char* k, uint16_t d) { uint16_t b; return getBytes(k, &b, 2) ? b : d; }
  void remove(const char* k) { if (strlen(k) > 15) abort(); g_prefs.erase(k); }
};
