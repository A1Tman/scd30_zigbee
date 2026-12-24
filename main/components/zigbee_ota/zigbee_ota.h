/**
 * @file zigbee_ota.h
 * @brief Firmware updates over Zigbee
 *
 * The device is an OTA upgrade client: it tells the coordinator which version
 * it runs and downloads a new image when the coordinator offers one. An image
 * is only accepted if it is signed with the same key as the running firmware.
 * After an update the new firmware has to prove itself (network joined and
 * measurements published), otherwise the previous version is restored.
 */

#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "esp_zigbee_core.h"

/* Identify the update files meant for this device. tools/make_ota.py uses the
 * same values; keep them in sync. */
#define ZIGBEE_OTA_MANUFACTURER_CODE   0x131B  /*!< Espressif */
#define ZIGBEE_OTA_IMAGE_TYPE          0x5C30  /*!< This firmware (SCD30 sensor) */
#define ZIGBEE_OTA_HW_VERSION          0x0001

/**
 * @brief Start the rollback guard. Call once, early at startup.
 *
 * Does nothing unless this is the first start after an update.
 * @param timeout_s Restore the previous firmware if zigbee_ota_report_healthy()
 *                  has not confirmed the new one within this time.
 */
void zigbee_ota_start_rollback_guard(uint32_t timeout_s);

/**
 * @brief Report that a measurement was published while connected to the network.
 *
 * Confirms new firmware after a few reports. Cheap to call when nothing is pending.
 */
void zigbee_ota_report_healthy(void);

/** @brief Add the OTA upgrade client cluster to the endpoint's cluster list. */
esp_err_t zigbee_ota_add_cluster(esp_zb_cluster_list_t *cluster_list);

/**
 * @brief Find the coordinator's update server and ask it for updates, now and daily.
 * @note Call from the Zigbee task when the network has been joined.
 */
void zigbee_ota_start_queries(void);

/** @brief Handler for ESP_ZB_CORE_OTA_UPGRADE_VALUE_CB_ID. */
esp_err_t zigbee_ota_handle_upgrade(const esp_zb_zcl_ota_upgrade_value_message_t *message);

/** @brief Handler for ESP_ZB_CORE_OTA_UPGRADE_QUERY_IMAGE_RESP_CB_ID. */
esp_err_t zigbee_ota_handle_query_response(const esp_zb_zcl_ota_upgrade_query_image_resp_message_t *message);
