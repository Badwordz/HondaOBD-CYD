#pragma once
#include "Arduino.h"
#include "SPI.h"
#include <memory>
#define FILE_WRITE "w"
#define FILE_READ "r"
extern std::map<std::string, std::string> g_fs; extern bool g_sd;
struct File { std::string nm; size_t pos = 0; bool ok = false, dir = false; size_t it = 0;
  operator bool() const { return ok; } void close() { ok = false; } void flush() {} const char* name() { return nm.c_str(); } size_t size() { return g_fs[nm].size(); }
  size_t print(const String& s) { if (!g_sd) return 0; g_fs[nm] += s.c_str(); return s.length(); } size_t print(char c) { return print(String(c)); } size_t print(int v) { return print(String(v)); } size_t println(const String& s) { return print(s + "\r\n"); }
  File openNextFile() { File f; size_t k = 0; for (auto& p : g_fs) if (k++ == it) { f.nm = p.first; f.ok = true; it++; break; } return f; }
  int available() { return g_fs[nm].size() - pos; } int read(uint8_t* b, size_t n) { size_t c = std::min(n, g_fs[nm].size() - pos); memcpy(b, g_fs[nm].data() + pos, c); pos += c; return c; } void seek(size_t p) { pos = p; }
  String readStringUntil(char t) { std::string o; auto& s = g_fs[nm]; while (pos < s.size()) { char c = s[pos++]; if (c == t) break; o += c; } return String(o); } };
struct SDClass { bool begin(int, SPIClass&, int, const char*, int, bool fmt) { if (fmt) abort(); return g_sd; } void end() {} bool exists(const char*) { return true; } void mkdir(const char*) {} uint64_t totalBytes() { return 8ull << 30; } uint64_t usedBytes() { return 1ull << 20; }
  File open(const String& n, const char* m = "r") { File f; if (!g_sd) return f; f.nm = n.c_str(); f.dir = f.nm == "/HondaOBD"; if (!strcmp(m, "w")) g_fs[f.nm] = ""; f.ok = f.dir || g_fs.count(f.nm); return f; } };
extern SDClass SD;
