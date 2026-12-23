#pragma once

#include <stdint.h>

// The node's busy wait; host time is driven by the tests, so it does nothing.
inline void esp_rom_delay_us(uint32_t) {}
