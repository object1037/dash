#include "orientation.h"

static uint8_t reverse_bits(uint8_t b) {
  b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
  b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
  return (b & 0xAA) >> 1 | (b & 0x55) << 1;
}

void rotate_180(uint8_t *buf, size_t size) {
  for (size_t i = 0; i < (size + 1) / 2; i++) {
    uint8_t first = buf[i];
    buf[i] = reverse_bits(buf[size - 1 - i]);
    buf[size - 1 - i] = reverse_bits(first);
  }
}

#ifdef ESP_PLATFORM
#include "esp_log.h"
#include "nvs.h"

// Not touched by the Matter factory reset
#define NVS_NAMESPACE "dash"
#define NVS_KEY "flipped"

static const char *TAG = "Orientation";

bool orientation_load(void) {
  nvs_handle_t nvs;
  uint8_t flipped = 0;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs);
  if (err == ESP_OK) {
    err = nvs_get_u8(nvs, NVS_KEY, &flipped);
    nvs_close(nvs);
  }
  if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
    ESP_LOGW(TAG, "Failed to load: %s", esp_err_to_name(err));
  }
  return flipped != 0;
}

void orientation_save(bool flipped) {
  nvs_handle_t nvs;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_set_u8(nvs, NVS_KEY, flipped);
    if (err == ESP_OK) {
      err = nvs_commit(nvs);
    }
    nvs_close(nvs);
  }
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Failed to save: %s", esp_err_to_name(err));
  }
}
#endif
