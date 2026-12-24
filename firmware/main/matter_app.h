#pragma once

#include <stddef.h>

#include "esp_err.h"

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

#ifdef __cplusplus
}
#endif
