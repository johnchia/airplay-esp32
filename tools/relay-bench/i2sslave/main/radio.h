// Step 16: the received audio sent by ESP-NOW, as the relay does it.
#pragma once
#include <stdint.h>

#define RADIO_SAMPLES 512 // pairs in a radio frame

// Supplied by the I2S side. Frames received since the port was last started;
// *epoch changes when that count starts again.
uint32_t bus_received(uint32_t *epoch);
// Copies frames as 16-bit pairs, n from the given one on.
void bus_copy(uint32_t from, int n, int16_t *out);

void radio_start(uint8_t channel);
void radio_stop(void);
void radio_clear(void);
void radio_print(void);
