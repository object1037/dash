#include "button.h"
#include "check.h"

#define STEP_MS 20

/* Holds the level for duration_ms and returns the last event, if any. */
static button_event_t run(button_state_t *state, bool pressed,
                          uint32_t duration_ms) {
  button_event_t last = BUTTON_NONE;
  for (uint32_t t = 0; t < duration_ms; t += STEP_MS) {
    button_event_t event = button_update(state, pressed, STEP_MS);
    if (event != BUTTON_NONE) {
      last = event;
    }
  }
  return last;
}

static void test_ignores_contact_bounce(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 20), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_NONE);
}

static void test_short_press_fires_once_after_the_double_click_window(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 200), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 400), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_SHORT);
  CHECK_EQ(run(&s, false, 1000), BUTTON_NONE);
}

static void test_just_under_five_seconds_is_short(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 4980), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 1000), BUTTON_SHORT);
}

static void test_long_press_fires_once_and_is_not_also_short(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 5000), BUTTON_LONG);
  CHECK_EQ(run(&s, true, 3000), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 1000), BUTTON_NONE);
  CHECK_EQ(run(&s, true, 200), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 1000), BUTTON_SHORT);
}

static void test_double_click_fires_once_on_second_release(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 100), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 200), BUTTON_NONE);
  CHECK_EQ(run(&s, true, 100), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_DOUBLE);
  CHECK_EQ(run(&s, false, 1000), BUTTON_NONE);
}

static void test_slow_clicks_are_two_short_presses(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 100), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 500), BUTTON_SHORT);
  CHECK_EQ(run(&s, true, 100), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 500), BUTTON_SHORT);
}

static void test_bounce_after_a_click_is_not_a_second_click(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 100), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_NONE);
  CHECK_EQ(run(&s, true, 20), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 1000), BUTTON_SHORT);
}

static void test_click_then_hold_is_only_a_long_press(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 100), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 200), BUTTON_NONE);
  CHECK_EQ(run(&s, true, 5000), BUTTON_LONG);
  CHECK_EQ(run(&s, false, 1000), BUTTON_NONE);
}

int main(void) {
  test_ignores_contact_bounce();
  test_short_press_fires_once_after_the_double_click_window();
  test_just_under_five_seconds_is_short();
  test_long_press_fires_once_and_is_not_also_short();
  test_double_click_fires_once_on_second_release();
  test_slow_clicks_are_two_short_presses();
  test_bounce_after_a_click_is_not_a_second_click();
  test_click_then_hold_is_only_a_long_press();
  return check_failures ? 1 : 0;
}
