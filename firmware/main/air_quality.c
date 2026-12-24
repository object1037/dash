#include "air_quality.h"

#include <math.h>
#include <stdbool.h>

#define CO2_MODERATE_RISING 800
#define CO2_MODERATE_FALLING 750
#define CO2_POOR_RISING 1000
#define CO2_POOR_FALLING 950

air_quality_t air_quality_next(air_quality_t prev, uint16_t co2_ppm) {
  if (co2_ppm == 0) {
    return AIR_QUALITY_UNKNOWN;
  }

  uint16_t poor_limit =
      prev == AIR_QUALITY_POOR ? CO2_POOR_FALLING : CO2_POOR_RISING;
  if (co2_ppm >= poor_limit) {
    return AIR_QUALITY_POOR;
  }

  bool was_elevated =
      prev == AIR_QUALITY_MODERATE || prev == AIR_QUALITY_POOR;
  uint16_t moderate_limit =
      was_elevated ? CO2_MODERATE_FALLING : CO2_MODERATE_RISING;
  return co2_ppm >= moderate_limit ? AIR_QUALITY_MODERATE : AIR_QUALITY_GOOD;
}

int16_t to_matter_temperature(float celsius) {
  return (int16_t)lroundf(celsius * 100.0f);
}

uint16_t to_matter_humidity(float percent) {
  if (percent < 0.0f) {
    return 0;
  }
  if (percent > 100.0f) {
    return 10000;
  }
  return (uint16_t)lroundf(percent * 100.0f);
}

uint16_t co2_average(const uint16_t *samples_ppm, int count) {
  uint32_t sum = 0;
  int valid = 0;
  for (int i = 0; i < count; i++) {
    if (samples_ppm[i] > 0) {
      sum += samples_ppm[i];
      valid++;
    }
  }
  return valid > 0 ? sum / valid : 0;
}
