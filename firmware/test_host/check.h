#pragma once

#include <stdio.h>

static int check_failures = 0;

#define CHECK_EQ(actual, expected)                                             \
  do {                                                                         \
    long actual_value = (long)(actual);                                        \
    long expected_value = (long)(expected);                                    \
    if (actual_value != expected_value) {                                      \
      printf("%s:%d: %s = %ld, expected %ld\n", __FILE__, __LINE__, #actual,   \
             actual_value, expected_value);                                    \
      check_failures++;                                                        \
    }                                                                          \
  } while (0)
