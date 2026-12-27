#pragma once
#include "Arduino.h"
#include "esp_spp_api.h"
#include "esp_gap_bt_api.h"
struct BTAddress { uint8_t a[6]; const uint8_t (*getNative() const)[6] { return &a; } String toString() const { char b[20]; snprintf(b, 20, "%02x:%02x:%02x:%02x:%02x:%02x", a[0],a[1],a[2],a[3],a[4],a[5]); return b; } };
struct BTAdvertisedDevice { std::string n; BTAddress ad; bool haveName() { return n.size(); } std::string getName() { return n; } BTAddress getAddress() { return ad; } int getRSSI() { return -50; } };
struct BTScanResults { std::vector<BTAdvertisedDevice> v; int getCount() { return v.size(); } BTAdvertisedDevice* getDevice(int i) { return &v[i]; } };
extern std::string elmAnswer(std::string); extern bool g_btUp; extern std::string g_btName, g_btNeedPin; extern esp_bt_pin_code_t _pin_code; extern uint8_t _pin_code_len;
struct BluetoothSerial { std::string rx, tx; BTScanResults res;
  void enableSSP() {} void disableSSP() {} template <class F> void onConfirmRequest(F) {} template <class F> void onAuthComplete(F) {} template <class F> void register_callback(F) {} void confirmReply(bool) {}
  bool begin(const char*, bool, bool = false) { return true; }
  bool connect(uint8_t*, int, esp_spp_sec_t, int) { delay(200); g_btUp = std::string((char*)_pin_code, _pin_code_len) == g_btNeedPin; return g_btUp; }
  bool connected(int = 0) { return g_btUp; } void disconnect() { g_btUp = false; }
  bool discoverAsync(void (*cb)(BTAdvertisedDevice*), int) { if (g_btName.size()) { static BTAdvertisedDevice d; d = {g_btName, {{1,2,3,4,5,6}}}; cb(&d); } return true; } void discoverAsyncStop() {}
  BTScanResults* discover(int) { return &res; }
  void print(const String& s) { std::string c = s.c_str(); while (c.size() && c.back() == '\r') c.pop_back(); rx += elmAnswer(c) + "\r\r>"; delay(100); }
  int available() { return rx.size(); } int read() { int c = rx[0]; rx.erase(0, 1); return c; } };
