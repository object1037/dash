#include "button.h"

#define DEBOUNCE_MS 40
#define DOUBLE_CLICK_MS 400
#define LONG_PRESS_MS 5000

button_event_t button_update(button_state_t *state, bool pressed,
                             uint32_t elapsed_ms) {
  if (pressed) {
    state->held_ms += elapsed_ms;
    if (state->held_ms >= LONG_PRESS_MS && !state->long_fired) {
      state->long_fired = true;
      state->clicked = false;
      return BUTTON_LONG;
    }
    return BUTTON_NONE;
  }

  bool is_click = state->held_ms >= DEBOUNCE_MS && !state->long_fired;
  state->held_ms = 0;
  state->long_fired = false;

  if (is_click && !state->clicked) {
    state->clicked = true;
    state->gap_ms = 0;
    return BUTTON_NONE;
  }
  if (is_click) {
    state->clicked = false;
    return BUTTON_DOUBLE;
  }
  if (state->clicked) {
    state->gap_ms += elapsed_ms;
    if (state->gap_ms >= DOUBLE_CLICK_MS) {
      state->clicked = false;
      return BUTTON_SHORT;
    }
  }
  return BUTTON_NONE;
}

#ifdef ESP_PLATFORM
#include <stdatomic.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_timer.h"

#define POLL_MS 20

static const char *TAG = "Button";
static int s_gpio;
static _Atomic button_event_t s_pending = BUTTON_NONE;

bool button_is_pressed(void) { return gpio_get_level(s_gpio) == 0; }

static void poll_button(void *arg) {
  static button_state_t state;
  button_event_t event = button_update(&state, button_is_pressed(), POLL_MS);
  if (event == BUTTON_LONG) {
    atomic_store(&s_pending, BUTTON_LONG);
  } else if (event != BUTTON_NONE) {
    // Do not replace a press that has not been handled yet
    button_event_t none = BUTTON_NONE;
    atomic_compare_exchange_strong(&s_pending, &none, event);
  }
}

esp_err_t button_start(int gpio) {
  s_gpio = gpio;
  gpio_config_t io_config = {
      .pin_bit_mask = 1ULL << gpio,
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
  };
  ESP_RETURN_ON_ERROR(gpio_config(&io_config), TAG, "gpio_config failed");

  esp_timer_create_args_t timer_args = {
      .callback = poll_button,
      .name = "button",
  };
  esp_timer_handle_t timer;
  ESP_RETURN_ON_ERROR(esp_timer_create(&timer_args, &timer), TAG,
                      "esp_timer_create failed");
  return esp_timer_start_periodic(timer, POLL_MS * 1000);
}

button_event_t button_take_event(void) {
  return atomic_exchange(&s_pending, BUTTON_NONE);
}
#endif
