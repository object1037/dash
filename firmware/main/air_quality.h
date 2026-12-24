#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Values match the Matter AirQualityEnum. */
typedef enum {
  AIR_QUALITY_UNKNOWN = 0,
  AIR_QUALITY_GOOD = 1,
  AIR_QUALITY_MODERATE = 3,
  AIR_QUALITY_POOR = 4,
} air_quality_t;

/* Level for a CO2 reading. The thresholds are lower when leaving a worse level
 * so that the level does not flicker around the limit. 0 ppm is not a valid
 * reading and gives AIR_QUALITY_UNKNOWN. */
air_quality_t air_quality_next(air_quality_t prev, uint16_t co2_ppm);

/* Average of the valid samples. 0 ppm means a failed reading and is left out;
 * the result is 0 if no sample is valid. */
uint16_t co2_average(const uint16_t *samples_ppm, int count);

/* Hundredths of a degree Celsius. */
int16_t to_matter_temperature(float celsius);

/* Hundredths of a percent, limited to 0-100 %. */
uint16_t to_matter_humidity(float percent);

#ifdef __cplusplus
}
#endif
