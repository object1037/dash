#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { BUTTON_NONE, BUTTON_SHORT, BUTTON_LONG } button_event_t;

typedef struct {
  uint32_t held_ms;
  bool long_fired;
} button_state_t;

/* Feed the button level at a fixed interval. BUTTON_SHORT is reported on
 * release, BUTTON_LONG once while the button is still held. */
button_event_t button_update(button_state_t *state, bool pressed,
                             uint32_t elapsed_ms);

#ifdef ESP_PLATFORM
#include "esp_err.h"

/* Watches an active low button in the background. */
esp_err_t button_start(int gpio);

/* Returns the pending event, if any, and clears it. */
button_event_t button_take_event(void);

bool button_is_pressed(void);
#endif
