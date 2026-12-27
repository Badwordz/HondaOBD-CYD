#pragma once
#include "Arduino.h"
typedef uint8_t esp_bt_pin_code_t[16]; typedef uint8_t esp_bd_addr_t[6];
#define ESP_BT_PIN_TYPE_FIXED 1
inline int esp_bt_gap_set_pin(int, uint8_t, uint8_t*) { return 0; } inline int esp_bt_gap_get_bond_device_num() { return 0; } inline void esp_bt_gap_get_bond_device_list(int*, esp_bd_addr_t*) {} inline void esp_bt_gap_remove_bond_device(uint8_t*) {}
