#include "air_quality.h"
#include "check.h"

static void test_first_reading(void) {
  CHECK_EQ(air_quality_next(AIR_QUALITY_UNKNOWN, 799), AIR_QUALITY_GOOD);
  CHECK_EQ(air_quality_next(AIR_QUALITY_UNKNOWN, 800), AIR_QUALITY_MODERATE);
  CHECK_EQ(air_quality_next(AIR_QUALITY_UNKNOWN, 1000), AIR_QUALITY_POOR);
}

static void test_rising(void) {
  CHECK_EQ(air_quality_next(AIR_QUALITY_GOOD, 799), AIR_QUALITY_GOOD);
  CHECK_EQ(air_quality_next(AIR_QUALITY_GOOD, 800), AIR_QUALITY_MODERATE);
  CHECK_EQ(air_quality_next(AIR_QUALITY_GOOD, 1000), AIR_QUALITY_POOR);
  CHECK_EQ(air_quality_next(AIR_QUALITY_MODERATE, 999), AIR_QUALITY_MODERATE);
  CHECK_EQ(air_quality_next(AIR_QUALITY_MODERATE, 1000), AIR_QUALITY_POOR);
}

static void test_falling(void) {
  CHECK_EQ(air_quality_next(AIR_QUALITY_POOR, 950), AIR_QUALITY_POOR);
  CHECK_EQ(air_quality_next(AIR_QUALITY_POOR, 949), AIR_QUALITY_MODERATE);
  CHECK_EQ(air_quality_next(AIR_QUALITY_POOR, 750), AIR_QUALITY_MODERATE);
  CHECK_EQ(air_quality_next(AIR_QUALITY_POOR, 749), AIR_QUALITY_GOOD);
  CHECK_EQ(air_quality_next(AIR_QUALITY_MODERATE, 750), AIR_QUALITY_MODERATE);
  CHECK_EQ(air_quality_next(AIR_QUALITY_MODERATE, 749), AIR_QUALITY_GOOD);
}

static void test_invalid_reading(void) {
  CHECK_EQ(air_quality_next(AIR_QUALITY_GOOD, 0), AIR_QUALITY_UNKNOWN);
}

static void test_average_leaves_out_failed_readings(void) {
  CHECK_EQ(co2_average((uint16_t[]){600, 1200}, 2), 900);
  CHECK_EQ(co2_average((uint16_t[]){0, 1200}, 2), 1200);
  CHECK_EQ(co2_average((uint16_t[]){1200, 0}, 2), 1200);
  CHECK_EQ(co2_average((uint16_t[]){0, 0}, 2), 0);
  CHECK_EQ(co2_average((uint16_t[]){40000, 40000}, 2), 40000);
}

static void test_unit_conversion(void) {
  CHECK_EQ(to_matter_temperature(23.456f), 2346);
  CHECK_EQ(to_matter_temperature(0.0f), 0);
  CHECK_EQ(to_matter_temperature(-5.126f), -513);
  CHECK_EQ(to_matter_humidity(45.678f), 4568);
  CHECK_EQ(to_matter_humidity(100.4f), 10000);
  CHECK_EQ(to_matter_humidity(-0.1f), 0);
}

int main(void) {
  test_first_reading();
  test_rising();
  test_falling();
  test_invalid_reading();
  test_average_leaves_out_failed_readings();
  test_unit_conversion();
  return check_failures ? 1 : 0;
}
