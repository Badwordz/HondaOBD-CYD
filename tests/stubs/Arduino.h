#pragma once
// Minimal mock of the Arduino/ESP32 environment, for host tests only.
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <ctime>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <algorithm>
#include <type_traits>
using std::min; using std::max;
#define PROGMEM
#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define OUTPUT 1
#define constrain(a,lo,hi) ((a)<(lo)?(lo):((a)>(hi)?(hi):(a)))
inline long map(long x,long a,long b,long c,long d){return (x-a)*(d-c)/(b-a)+c;}
#define strlcpy my_strlcpy
static inline size_t my_strlcpy(char* d, const char* s, size_t n) { size_t l = strlen(s); if (n) { size_t c = l >= n ? n - 1 : l; memcpy(d, s, c); d[c] = 0; } return l; }

// ---- gesimuleerde tijd en hardware ----
extern unsigned long g_ms;
extern int g_pin[64];
extern int g_ledc[64];
extern int g_tone;
extern bool g_restart;
struct RestartException {};
inline unsigned long millis() { return g_ms; }
inline unsigned long micros() { return g_ms * 1000UL; }
extern std::function<void()> g_onDelay;
inline void delay(unsigned long ms) { g_ms += ms; if (g_onDelay) g_onDelay(); }
inline void pinMode(int, int) {} inline void rgbLedWrite(int, int, int, int) {}
inline int digitalRead(int p) { return g_pin[p]; }
inline void digitalWrite(int p, int v) { g_pin[p] = v; }
inline void tone(int, unsigned f) { g_tone = f; }
inline void noTone(int) { g_tone = 0; }
inline bool ledcAttach(int, uint32_t, uint8_t) { return true; }
inline void ledcWrite(int p, uint32_t v) { g_ledc[p] = v; }
inline uint32_t esp_random() { return 12345678u; }
inline void configTzTime(const char*, const char*, const char* = nullptr) {}


class String {
  std::string s;
public:
  String() {} String(const char* c) : s(c ? c : "") {} String(const std::string& x) : s(x) {}
  String(char c) : s(1, c) {}
  template <class T, typename std::enable_if<std::is_integral<T>::value && !std::is_same<T,char>::value, int>::type = 0> explicit String(T v) : s(std::to_string(v)) {}
  template <class T, typename std::enable_if<std::is_integral<T>::value, int>::type = 0> explicit String(T v, int base) { char b[8]; snprintf(b, 8, base == 16 ? "%x" : "%d", (int)v); s = b; }
  explicit String(float v, int d = 2) { char b[40]; snprintf(b, 40, "%.*f", (int)d, v); s = b; }
  explicit String(double v, int d = 2) { char b[40]; snprintf(b, 40, "%.*f", (int)d, v); s = b; }
  const char* c_str() const { return s.c_str(); }
  size_t length() const { return s.size(); }
  String substring(size_t a, size_t b = std::string::npos) const { if (a > s.size()) return String(); return String(s.substr(a, b == std::string::npos ? b : b - a)); }
  void trim() { size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n"); s = a == std::string::npos ? "" : s.substr(a, b - a + 1); }
  void toUpperCase() { for (auto& c : s) c = toupper(c); }
  void replace(const String& a, const String& b) { size_t p = 0; while ((p = s.find(a.s, p)) != std::string::npos) { s.replace(p, a.s.size(), b.s); p += b.s.size(); } }
  void replace(char a, char b) { for (auto& c : s) if (c == a) c = b; }
  int indexOf(const String& x, int f = 0) const { auto p = s.find(x.s, f); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(char x, int f = 0) const { auto p = s.find(x, f); return p == std::string::npos ? -1 : (int)p; }
  int lastIndexOf(char x) const { auto p = s.rfind(x); return p == std::string::npos ? -1 : (int)p; }
  bool startsWith(const String& x) const { return s.compare(0, x.s.size(), x.s) == 0; }
  bool endsWith(const String& x) const { return s.size() >= x.s.size() && s.compare(s.size() - x.s.size(), x.s.size(), x.s) == 0; }
  float toFloat() const { return atof(s.c_str()); }
  String& operator+=(const String& o) { s += o.s; return *this; } String& operator+=(const char* o) { s += o; return *this; } String& operator+=(char c) { s += c; return *this; }
  friend String operator+(const String& a, const String& b) { return String(a.s + b.s); }
  friend String operator+(const char* a, const String& b) { return String(std::string(a) + b.s); }
  friend String operator+(const String& a, const char* b) { return String(a.s + b); }
  bool operator==(const String& o) const { return s == o.s; } bool operator==(const char* o) const { return s == o; }
  bool operator!=(const String& o) const { return s != o.s; } bool operator!=(const char* o) const { return s != o; }
  bool operator<(const String& o) const { return s < o.s; }
  char operator[](size_t i) const { if (i >= s.size()) { std::fprintf(stderr, "String index buiten bereik\n"); abort(); } return s[i]; }
};
typedef bool boolean; typedef uint8_t byte;
#define INPUT 0
#define HEX 16
#define PI 3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295
#define ADC_0db 0
#define NULLTASK 0
#define pdPASS 1
#define pdTRUE 1
#define ESP_ARDUINO_VERSION_MAJOR 3
#define CONFIG_BT_SSP_ENABLED 1
#define CONFIG_BT_SPP_ENABLED 1
#define pgm_read_word(p) (*(p))
#define isnan std::isnan
extern int g_ldr;
inline int analogRead(int) { return g_ldr; } inline void analogSetPinAttenuation(int, int) {} inline void delayMicroseconds(int) {} inline void ledcDetach(int) {}
extern std::string g_log;
struct SerialStub { void begin(int) {} void flush() {} void setTxTimeoutMs(int) {} template <typename... A> void printf(const char* f, A... a) { char b[400]; snprintf(b, 400, f, a...); g_log += b; } void println(const char* s) { g_log += s; g_log += "\n"; } void println(const String& s) { println(s.c_str()); } };
extern SerialStub Serial;
struct EspClass { unsigned getFreeHeap() { return 60000; } unsigned getMaxAllocHeap() { return 60000; } void restart() { g_restart = true; throw RestartException(); } };
extern EspClass ESP;

// ---- FreeRTOS ----
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
typedef void* SemaphoreHandle_t;
#define portMAX_DELAY 0xFFFFFFFF
#define pdMS_TO_TICKS(x) (x)
inline void vTaskDelay(unsigned n) { delay(n); } inline void vTaskDelete(void*) {} inline void vTaskPrioritySet(void*, int) {}
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return (void*)1; } inline SemaphoreHandle_t xSemaphoreCreateMutex() { return (void*)1; } inline SemaphoreHandle_t xSemaphoreCreateBinary() { return (void*)1; }
inline int xSemaphoreTake(SemaphoreHandle_t, unsigned) { return 1; } inline int xSemaphoreGive(SemaphoreHandle_t) { return 1; } inline int xSemaphoreTakeRecursive(SemaphoreHandle_t, unsigned) { return 1; } inline int xSemaphoreGiveRecursive(SemaphoreHandle_t) { return 1; }
extern std::function<void()> g_replay; inline int xTaskCreatePinnedToCore(void (*f)(void*), const char* n, int, void* p, int, void* h, int) { if (h) *(void**)h = (void*)1; if (!strcmp(n, "replay")) f(p); return 1; }
