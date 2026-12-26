#include "check.h"
#include "orientation.h"

static void test_reverses_bytes_and_bits(void) {
  uint8_t odd[] = {0x80, 0x03, 0x16};
  rotate_180(odd, sizeof(odd));
  CHECK_EQ(odd[0], 0x68);
  CHECK_EQ(odd[1], 0xC0);
  CHECK_EQ(odd[2], 0x01);

  uint8_t even[] = {0x80, 0x03};
  rotate_180(even, sizeof(even));
  CHECK_EQ(even[0], 0xC0);
  CHECK_EQ(even[1], 0x01);
}

static void test_twice_restores_the_picture(void) {
  uint8_t buf[256];
  for (int i = 0; i < 256; i++) {
    buf[i] = i;
  }
  rotate_180(buf, sizeof(buf));
  rotate_180(buf, sizeof(buf));
  for (int i = 0; i < 256; i++) {
    CHECK_EQ(buf[i], i);
  }
}

int main(void) {
  test_reverses_bytes_and_bits();
  test_twice_restores_the_picture();
  return check_failures ? 1 : 0;
}
