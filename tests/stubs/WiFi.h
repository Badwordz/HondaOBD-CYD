#pragma once
#include "Arduino.h"
// Mock of a Wi-Fi ELM327: g_wifi holds the networks (name, open), the socket answers with elmAnswer().
#define WL_CONNECTED 3
#define WIFI_OFF 0
#define WIFI_STA 1
#define WIFI_AUTH_OPEN 0
std::string elmAnswer(std::string c);
struct Net { std::string ssid; bool open; }; extern std::vector<Net> g_wifi; extern bool g_wifiDrop, g_wifiMute;
struct IPAddress { uint8_t b[4]; IPAddress(int a = 0, int c = 0, int d = 0, int e = 0) { b[0] = a; b[1] = c; b[2] = d; b[3] = e; } bool operator==(const IPAddress& o) const { return !memcmp(b, o.b, 4); } String toString() const { char s[20]; snprintf(s, 20, "%d.%d.%d.%d", b[0], b[1], b[2], b[3]); return String(s); } };
struct WiFiClass { int mode_ = 0; bool con = false; void persistent(bool) {} void setAutoReconnect(bool) {} void mode(int m) { mode_ = m; if (!m) con = false; } int getMode() { return mode_; } void setSleep(bool) {} int scanNetworks(bool, bool, bool, int) { delay(2000); return g_wifi.size(); } String SSID(int i) { return String(g_wifi[i].ssid); } int RSSI(int i) { return -50 - i; } int encryptionType(int i) { return g_wifi[i].open ? 0 : 3; } void scanDelete() {} void begin(const char*) { con = true; } int status() { return con && !g_wifiDrop ? WL_CONNECTED : 6; } void disconnect(bool = false) { con = false; } IPAddress gatewayIP() { return IPAddress(192, 168, 0, 10); } };
extern WiFiClass WiFi;
struct WiFiClient { bool up = false; std::string rx, tx; bool connect(IPAddress, int port, int) { up = port == 35000; return up; } void setNoDelay(bool) {} void stop() { up = false; rx.clear(); } bool connected() { return up && !g_wifiDrop; } int available() { return rx.size(); } int read() { char c = rx[0]; rx.erase(0, 1); return (uint8_t)c; }
  size_t write(const uint8_t* p, size_t n) { for (size_t i = 0; i < n; i++) if (p[i] == '\r') { if (!g_wifiMute) rx += elmAnswer(tx) + "\r\r>"; tx.clear(); delay(40); } else tx += p[i]; return n; } };
