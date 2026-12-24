#include "matter_app.h"

#include <app-common/zap-generated/cluster-enums.h>
#include <app/clusters/air-quality-server/AirQualityCluster.h>
#include <app/clusters/relative-humidity-measurement-server/CodegenIntegration.h>
#include <app/clusters/temperature-measurement-server/CodegenIntegration.h>
#include <app/server/Server.h>
#include <data_model_provider/esp_matter_data_model_provider.h>
#include <esp_log.h>
#include <esp_matter.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs_flash.h>
#include <setup_payload/OnboardingCodesUtil.h>

#include "air_quality.h"

using namespace esp_matter;
using namespace chip::app::Clusters;

static const char *TAG = "Matter";

static uint16_t s_air_ep;
static uint16_t s_temp_ep;
static uint16_t s_humidity_ep;

static void on_device_event(const chip::DeviceLayer::ChipDeviceEvent *event,
                            intptr_t) {}

static esp_err_t on_attribute_update(attribute::callback_type_t, uint16_t,
                                     uint32_t, uint32_t,
                                     esp_matter_attr_val_t *, void *) {
  return ESP_OK;
}

static esp_err_t on_identify(identification::callback_type_t, uint16_t, uint8_t,
                             uint8_t, void *) {
  return ESP_OK;
}

static esp_err_t init_nvs() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    err = nvs_flash_erase();
    if (err == ESP_OK) {
      err = nvs_flash_init();
    }
  }
  return err;
}

static esp_err_t add_co2(endpoint_t *endpoint) {
  cluster_t *air_quality = cluster::get(endpoint, AirQuality::Id);
  if (air_quality == nullptr ||
      cluster::air_quality::feature::moderate::add(air_quality) != ESP_OK) {
    return ESP_FAIL;
  }

  namespace concentration = cluster::concentration_measurement;
  concentration::config_t config;
  config.feature_flags = concentration::feature::numeric_measurement::get_id();
  config.features.numeric_measurement.measurement_unit = static_cast<uint8_t>(
      CarbonDioxideConcentrationMeasurement::MeasurementUnitEnum::kPpm);
  return cluster::carbon_dioxide_concentration_measurement::create(
             endpoint, &config, CLUSTER_FLAG_SERVER) != nullptr
             ? ESP_OK
             : ESP_FAIL;
}

esp_err_t matter_app_start(void) {
  esp_err_t err = init_nvs();
  if (err != ESP_OK) {
    return err;
  }

  node::config_t node_config;
  node_t *node = node::create(&node_config, on_attribute_update, on_identify);
  if (node == nullptr) {
    return ESP_FAIL;
  }

  endpoint::air_quality_sensor::config_t air_config;
  endpoint_t *air = endpoint::air_quality_sensor::create(
      node, &air_config, ENDPOINT_FLAG_NONE, nullptr);
  if (air == nullptr || add_co2(air) != ESP_OK) {
    return ESP_FAIL;
  }

  endpoint::temperature_sensor::config_t temp_config;
  endpoint_t *temp = endpoint::temperature_sensor::create(
      node, &temp_config, ENDPOINT_FLAG_NONE, nullptr);
  endpoint::humidity_sensor::config_t humidity_config;
  endpoint_t *humidity = endpoint::humidity_sensor::create(
      node, &humidity_config, ENDPOINT_FLAG_NONE, nullptr);
  if (temp == nullptr || humidity == nullptr) {
    return ESP_FAIL;
  }

  s_air_ep = endpoint::get_id(air);
  s_temp_ep = endpoint::get_id(temp);
  s_humidity_ep = endpoint::get_id(humidity);

  return esp_matter::start(on_device_event);
}

esp_err_t matter_app_get_pairing_codes(char *qr, size_t qr_size, char *manual,
                                       size_t manual_size) {
  const lock::ScopedChipStackLock stack_lock(portMAX_DELAY);
  const chip::RendezvousInformationFlags flags(
      chip::RendezvousInformationFlag::kBLE);
  chip::MutableCharSpan qr_span(qr, qr_size);
  chip::MutableCharSpan manual_span(manual, manual_size);

  CHIP_ERROR err = GetQRCode(qr_span, flags);
  if (err == CHIP_NO_ERROR) {
    err = GetManualPairingCode(manual_span, flags);
  }
  if (err != CHIP_NO_ERROR) {
    ESP_LOGE(TAG, "Failed to get pairing codes: %" CHIP_ERROR_FORMAT,
             err.Format());
    return ESP_FAIL;
  }
  return ESP_OK;
}

static void set_co2(uint16_t co2_ppm) {
  // Null tells the controller that there is no reading
  esp_matter_attr_val_t value = esp_matter_nullable_float(
      co2_ppm > 0 ? nullable<float>(co2_ppm) : nullable<float>());
  esp_err_t err = attribute::update(
      s_air_ep, CarbonDioxideConcentrationMeasurement::Id,
      CarbonDioxideConcentrationMeasurement::Attributes::MeasuredValue::Id,
      &value);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Failed to update CO2: %s", esp_err_to_name(err));
  }
}

static void set_air_quality(air_quality_t level) {
  auto *cluster = static_cast<AirQualityCluster *>(
      data_model::provider::get_instance().registry().Get(
          chip::app::ConcreteClusterPath(s_air_ep, AirQuality::Id)));
  if (cluster == nullptr) {
    ESP_LOGW(TAG, "Air Quality cluster not found");
    return;
  }
  cluster->SetAirQuality(static_cast<AirQuality::AirQualityEnum>(level));
}

void matter_app_publish(const scd40_measurement_t *meas) {
  static air_quality_t level = AIR_QUALITY_UNKNOWN;

  if (!esp_matter::is_started()) {
    return;
  }

  level = air_quality_next(level, meas->co2);
  set_co2(meas->co2);

  const lock::ScopedChipStackLock stack_lock(portMAX_DELAY);
  set_air_quality(level);

  CHIP_ERROR err = TemperatureMeasurement::SetMeasuredValue(
      s_temp_ep, chip::app::DataModel::MakeNullable(
                     to_matter_temperature(meas->temperature)));
  if (err != CHIP_NO_ERROR) {
    ESP_LOGW(TAG, "Failed to update temperature: %" CHIP_ERROR_FORMAT,
             err.Format());
  }
  err = RelativeHumidityMeasurement::SetMeasuredValue(
      s_humidity_ep,
      chip::app::DataModel::MakeNullable(to_matter_humidity(meas->humidity)));
  if (err != CHIP_NO_ERROR) {
    ESP_LOGW(TAG, "Failed to update humidity: %" CHIP_ERROR_FORMAT,
             err.Format());
  }
}

matter_status_t matter_app_poll(void) {
  static bool was_paired = false;

  if (!esp_matter::is_started()) {
    return MATTER_STANDALONE;
  }

  const lock::ScopedChipStackLock stack_lock(portMAX_DELAY);
  chip::Server &server = chip::Server::GetInstance();
  if (server.GetFabricTable().FabricCount() > 0) {
    // Until the fail-safe is fully disarmed the pairing can be rolled back
    if (server.GetFailSafeContext().IsFailSafeFullyDisarmed()) {
      was_paired = true;
    }
    return MATTER_PAIRED;
  }
  if (was_paired) {
    return MATTER_REMOVED;
  }
  return server.GetCommissioningWindowManager().IsCommissioningWindowOpen()
             ? MATTER_PAIRING
             : MATTER_STANDALONE;
}

void matter_app_reopen_pairing(void) {
  if (!esp_matter::is_started()) {
    return;
  }

  const lock::ScopedChipStackLock stack_lock(portMAX_DELAY);
  chip::Server &server = chip::Server::GetInstance();
  if (server.GetFabricTable().FabricCount() > 0 ||
      !server.GetFailSafeContext().IsFailSafeFullyDisarmed()) {
    return; // paired, or pairing right now
  }
  // Close an open window first so that its 15 minutes start over
  server.GetCommissioningWindowManager().CloseCommissioningWindow();
  CHIP_ERROR err =
      server.GetCommissioningWindowManager().OpenBasicCommissioningWindow();
  if (err != CHIP_NO_ERROR) {
    ESP_LOGE(TAG, "Failed to open the pairing window: %" CHIP_ERROR_FORMAT,
             err.Format());
  }
}

void matter_app_factory_reset(void) {
  if (esp_matter::is_started()) {
    // Restarts from the Matter task
    esp_matter::factory_reset();
    vTaskDelay(pdMS_TO_TICKS(10000));
    ESP_LOGE(TAG, "Factory reset did not restart the device");
  }
  nvs_flash_erase();
  esp_restart();
}
