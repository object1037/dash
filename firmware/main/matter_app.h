#pragma once

#include <stddef.h>

#include "esp_err.h"
#include "scd40.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Creates the Matter node (air quality, temperature, humidity) and starts the
 * Matter stack. On failure the device keeps working as a standalone monitor. */
esp_err_t matter_app_start(void);

/* Call only after matter_app_start() succeeded. qr receives the "MT:..."
 * payload and manual the 11 digit code. */
esp_err_t matter_app_get_pairing_codes(char *qr, size_t qr_size, char *manual,
                                       size_t manual_size);

/* Sends a measurement to the paired controllers. Does nothing if Matter is not
 * running. */
void matter_app_publish(const scd40_measurement_t *meas);

typedef enum {
  MATTER_STANDALONE, // not running, or unpaired with the pairing window closed
  MATTER_PAIRING,    // unpaired and waiting for a controller
  MATTER_PAIRED,
  MATTER_REMOVED, // was paired, then removed by the last controller
} matter_status_t;

/* Call regularly from a single task. */
matter_status_t matter_app_poll(void);

/* Opens the pairing window for another 15 minutes. Does nothing if paired or if
 * a controller is pairing right now. */
void matter_app_reopen_pairing(void);

/* Erases the pairing and the Wi-Fi settings, then restarts. Do not call while
 * the button is held: GPIO9 selects the boot mode. */
void matter_app_factory_reset(void);

#ifdef __cplusplus
}
#endif
