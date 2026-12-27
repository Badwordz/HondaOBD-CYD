#pragma once
#define ESP_SLEEP_WAKEUP_TIMER 4
struct SleepEx {}; inline int esp_sleep_get_wakeup_cause() { return 0; } inline void esp_sleep_enable_timer_wakeup(uint64_t) {} inline void esp_deep_sleep_start() { throw SleepEx(); }
