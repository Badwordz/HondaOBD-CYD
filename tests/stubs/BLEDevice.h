#pragma once
#include "Arduino.h"
struct BLEUUID { BLEUUID(uint16_t) {} std::string toString() { return ""; } };
struct BLEAddress { std::string toString() { return ""; } };
struct BLEAdvertisedDevice { bool haveServiceUUID() { return false; } bool isAdvertisingService(BLEUUID) { return false; } std::string getName() { return ""; } BLEAddress getAddress() { return {}; } int getRSSI() { return 0; } };
struct BLERemoteCharacteristic { bool canNotify() { return 0; } bool canIndicate() { return 0; } bool canWrite() { return 0; } bool canWriteNoResponse() { return 0; } template <class F> void registerForNotify(F) {} void writeValue(uint8_t*, size_t, bool) {} };
struct BLERemoteService { BLERemoteCharacteristic* getCharacteristic(BLEUUID) { return 0; } std::map<std::string, BLERemoteCharacteristic*>* getCharacteristics() { return 0; } BLEUUID getUUID() { return BLEUUID(0); } };
struct BLEClient { bool connect(BLEAdvertisedDevice*) { return false; } BLERemoteService* getService(BLEUUID) { return 0; } std::map<std::string, BLERemoteService*>* getServices() { return 0; } void disconnect() {} bool updateConnParams(int, int, int, int) { return true; } bool isConnected() { return 0; } };
struct BLEScanResults { int getCount() { return 0; } BLEAdvertisedDevice getDevice(int) { return {}; } };
struct BLEScan { void setActiveScan(bool) {} void setInterval(int) {} void setWindow(int) {} BLEScanResults* start(int, bool) { return 0; } void clearResults() {} };
struct BLEDevice { static void init(const char*) {} static void deinit(bool) {} static BLEScan* getScan() { static BLEScan s; return &s; } static BLEClient* createClient() { return new BLEClient; } };
