#pragma once
// PIN instellen voor klassieke Bluetooth, onafhankelijk van de versie van de esp32-core.
// In een aantal 3.0.x-versies ontbreekt BluetoothSerial::setPin() (die zit daar alleen in
// builds zonder SSP). De PIN zelf staat dan wel in deze twee globale variabelen.
#include <BluetoothSerial.h>
#include "esp_gap_bt_api.h"

extern esp_bt_pin_code_t _pin_code;
extern uint8_t _pin_code_len;

template <class T> auto btSetPinImpl(T& b, const char* pin, uint8_t len, int) -> decltype((void)b.setPin(pin, len)) {
  b.setPin(pin, len);
}
template <class T> auto btSetPinImpl(T& b, const char* pin, uint8_t len, long) -> decltype((void)b.setPin(pin)) {
  (void)len; b.setPin(pin);
}
template <class T> void btSetPinImpl(T&, const char* pin, uint8_t len, ...) {
  if (len == 0 || len > 16) return;
  memcpy(_pin_code, pin, len);
  _pin_code_len = len;
  esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, _pin_code_len, _pin_code);
}
inline void btSetPin(BluetoothSerial& b, const char* pin) { btSetPinImpl(b, pin, (uint8_t)strlen(pin), 0); }
