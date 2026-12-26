#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Rotates a 1 bit per pixel picture in place. Rows must fill whole bytes. */
void rotate_180(uint8_t *buf, size_t size);

#ifdef ESP_PLATFORM
/* NVS must be initialized. Returns false (not flipped) if nothing is saved. */
bool orientation_load(void);

void orientation_save(bool flipped);
#endif
