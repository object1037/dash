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

static void test_short_press_fires_once_on_release(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 200), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_SHORT);
  CHECK_EQ(run(&s, false, 200), BUTTON_NONE);
}

static void test_just_under_five_seconds_is_short(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 4980), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_SHORT);
}

static void test_long_press_fires_once_and_is_not_also_short(void) {
  button_state_t s = {0};
  CHECK_EQ(run(&s, true, 5000), BUTTON_LONG);
  CHECK_EQ(run(&s, true, 3000), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_NONE);
  CHECK_EQ(run(&s, true, 200), BUTTON_NONE);
  CHECK_EQ(run(&s, false, 20), BUTTON_SHORT);
}

int main(void) {
  test_ignores_contact_bounce();
  test_short_press_fires_once_on_release();
  test_just_under_five_seconds_is_short();
  test_long_press_fires_once_and_is_not_also_short();
  return check_failures ? 1 : 0;
}
