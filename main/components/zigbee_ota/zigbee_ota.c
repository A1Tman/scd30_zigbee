/**
 * @file zigbee_ota.c
 * @brief Firmware updates over Zigbee
 */

#include "zigbee_ota.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_zigbee_attribute.h"
#include "esp_zigbee_cluster.h"
#include "esp_zigbee_ota.h"
#include "ha/esp_zigbee_ha_standard.h"

#include "ota_element_parser.h"
#include "zigbee_handler.h"

static const char *TAG = "ZIGBEE_OTA";

#define OTA_MAX_BLOCK_SIZE         223               /*!< Largest block we accept; the server picks the size */
#define OTA_QUERY_INTERVAL_MIN     (24 * 60)         /*!< Ask for updates once a day */
#define OTA_FIRST_QUERY_DELAY_MS   (10 * 1000)       /*!< Let the join settle first */
#define OTA_SERVER_RETRY_MS        (10 * 60 * 1000)  /*!< Look for the update server again after this */
#define OTA_RESTART_DELAY_US       (2 * 1000 * 1000) /*!< Let the last radio messages go out before restarting */
#define OTA_HEALTHY_REPORTS        6                 /*!< Published measurements that confirm new firmware */
#define OTA_FILE_OVERHEAD          62                /*!< OTA file header (56) plus element header (6) */

/* Download state, only used from the Zigbee task */
static esp_ota_handle_t s_ota_handle = 0;
static const esp_partition_t *s_partition = NULL;
static ota_element_parser_t s_parser;
static bool s_writing = false;       /*!< s_ota_handle is open */
static bool s_verified = false;      /*!< Image complete and signature checked */
static uint8_t s_logged_percent = 0;
static bool s_query_scheduled = false;
static bool s_server_found = false;

/* Rollback guard, shared between tasks */
static atomic_bool s_pending_verify = false;
static esp_timer_handle_t s_rollback_timer = NULL;

/* ---------------------------- Rollback guard ---------------------------- */

static void rollback_timer_cb(void *arg)
{
    if (!atomic_exchange(&s_pending_verify, false)) {
        return;
    }
    ESP_LOGE(TAG, "New firmware did not become healthy in time; restoring the previous version");
    esp_err_t err = esp_ota_mark_app_invalid_rollback_and_reboot();
    // Only returns on failure
    ESP_LOGE(TAG, "Rollback failed: %s; keeping this firmware", esp_err_to_name(err));
}

void zigbee_ota_start_rollback_guard(uint32_t timeout_s)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(running, &state) != ESP_OK || state != ESP_OTA_IMG_PENDING_VERIFY) {
        return;
    }

    atomic_store(&s_pending_verify, true);
    const esp_timer_create_args_t args = {
        .callback = rollback_timer_cb,
        .name = "ota_rollback",
    };
    esp_err_t err = esp_timer_create(&args, &s_rollback_timer);
    if (err == ESP_OK) {
        err = esp_timer_start_once(s_rollback_timer, (uint64_t)timeout_s * 1000000ULL);
    }
    if (err == ESP_OK) {
        ESP_LOGW(TAG, "First start after an update; rolling back in %" PRIu32 " s unless confirmed", timeout_s);
    } else {
        // Still protected: any restart before confirmation restores the old firmware.
        ESP_LOGE(TAG, "Failed to start rollback timer: %s", esp_err_to_name(err));
    }
}

void zigbee_ota_report_healthy(void)
{
    static uint8_t reports = 0;

    if (!atomic_load(&s_pending_verify) || ++reports < OTA_HEALTHY_REPORTS) {
        return;
    }
    if (!atomic_exchange(&s_pending_verify, false)) {
        return;     // The rollback timer got there first
    }
    if (s_rollback_timer) {
        esp_timer_stop(s_rollback_timer);
    }
    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "New firmware works; update confirmed");
    } else {
        ESP_LOGE(TAG, "Failed to confirm new firmware: %s", esp_err_to_name(err));
    }
}

/* ---------------------------- Cluster setup ----------------------------- */

static uint32_t running_file_version(void)
{
    uint32_t version = 0;
    const char *text = esp_app_get_description()->version;
    if (!ota_version_from_string(text, &version)) {
        ESP_LOGE(TAG, "PROJECT_VER \"%s\" is not major.minor.patch; reporting version 0", text);
    }
    return version;
}

esp_err_t zigbee_ota_add_cluster(esp_zb_cluster_list_t *cluster_list)
{
    esp_zb_ota_cluster_cfg_t cluster_cfg = {
        .ota_upgrade_file_version = running_file_version(),
        .ota_upgrade_downloaded_file_ver = ESP_ZB_ZCL_OTA_UPGRADE_DOWNLOADED_FILE_VERSION_DEF_VALUE,
        .ota_upgrade_manufacturer = ZIGBEE_OTA_MANUFACTURER_CODE,
        .ota_upgrade_image_type = ZIGBEE_OTA_IMAGE_TYPE,
    };
    esp_zb_attribute_list_t *cluster = esp_zb_ota_cluster_create(&cluster_cfg);
    ESP_RETURN_ON_FALSE(cluster, ESP_ERR_NO_MEM, TAG, "Failed to create OTA cluster");

    esp_zb_zcl_ota_upgrade_client_variable_t client = {
        .timer_query = OTA_QUERY_INTERVAL_MIN,
        .hw_version = ZIGBEE_OTA_HW_VERSION,
        .max_data_size = OTA_MAX_BLOCK_SIZE,
    };
    uint16_t server_addr = ESP_ZB_ZCL_OTA_UPGRADE_SERVER_ADDR_DEF_VALUE;
    uint8_t server_ep = ESP_ZB_ZCL_OTA_UPGRADE_SERVER_ENDPOINT_DEF_VALUE;

    ESP_RETURN_ON_ERROR(esp_zb_ota_cluster_add_attr(cluster, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_CLIENT_DATA_ID, &client),
                        TAG, "Failed to add OTA client data");
    ESP_RETURN_ON_ERROR(esp_zb_ota_cluster_add_attr(cluster, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ADDR_ID, &server_addr),
                        TAG, "Failed to add OTA server address");
    ESP_RETURN_ON_ERROR(esp_zb_ota_cluster_add_attr(cluster, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ENDPOINT_ID, &server_ep),
                        TAG, "Failed to add OTA server endpoint");
    ESP_RETURN_ON_ERROR(esp_zb_cluster_list_add_ota_cluster(cluster_list, cluster, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE),
                        TAG, "Failed to add OTA cluster");

    ESP_LOGI(TAG, "Firmware %s (file version 0x%08" PRIx32 "), Zigbee updates enabled",
             esp_app_get_description()->version, cluster_cfg.ota_upgrade_file_version);
    return ESP_OK;
}

/* --------------------------- Asking for updates -------------------------- */

static void find_server_alarm(uint8_t unused);

static void schedule_find_server(uint32_t delay_ms)
{
    if (!s_query_scheduled) {
        s_query_scheduled = true;
        esp_zb_scheduler_alarm(find_server_alarm, 0, delay_ms);
    }
}

static void server_found_cb(esp_zb_zdp_status_t status, uint16_t addr, uint8_t endpoint, void *user_ctx)
{
    if (s_server_found) {
        return;
    }
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "No update server found on the coordinator (status 0x%02x); trying again later", status);
        schedule_find_server(OTA_SERVER_RETRY_MS);
        return;
    }

    s_server_found = true;
    ESP_LOGI(TAG, "Update server: 0x%04x endpoint %u", addr, endpoint);
    esp_zb_ota_upgrade_client_query_interval_set(HA_CUSTOM_CO2_ENDPOINT, OTA_QUERY_INTERVAL_MIN);
    // The header calls these (server_ep, server_addr), but the library takes the address first.
    esp_err_t err = esp_zb_ota_upgrade_client_query_image_req(addr, endpoint);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to ask for updates: %s", esp_err_to_name(err));
    }
}

static void find_server_alarm(uint8_t unused)
{
    s_query_scheduled = false;
    if (s_writing || s_verified) {
        return;     // An update is already running
    }

    uint16_t cluster_id = ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE;
    esp_zb_zdo_match_desc_req_param_t request = {
        .dst_nwk_addr = 0x0000,         // Coordinator
        .addr_of_interest = 0x0000,
        .profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .num_in_clusters = 1,
        .num_out_clusters = 0,
        .cluster_list = &cluster_id,
    };
    s_server_found = false;
    esp_err_t err = esp_zb_zdo_match_cluster(&request, server_found_cb, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to look for the update server: %s", esp_err_to_name(err));
        schedule_find_server(OTA_SERVER_RETRY_MS);
    }
}

void zigbee_ota_start_queries(void)
{
    schedule_find_server(OTA_FIRST_QUERY_DELAY_MS);
}

/* ------------------------------- Download -------------------------------- */

static void discard_download(void)
{
    if (s_writing) {
        esp_ota_abort(s_ota_handle);
        s_writing = false;
    }
    s_verified = false;
}

static esp_err_t begin_download(void)
{
    discard_download();

    s_partition = esp_ota_get_next_update_partition(NULL);
    ESP_RETURN_ON_FALSE(s_partition, ESP_ERR_NOT_FOUND, TAG, "No update partition");

    // Erase while writing: erasing everything up front would block the Zigbee task for seconds.
    ESP_RETURN_ON_ERROR(esp_ota_begin(s_partition, OTA_WITH_SEQUENTIAL_WRITES, &s_ota_handle),
                        TAG, "Failed to start writing to %s", s_partition->label);
    s_writing = true;
    s_logged_percent = 0;
    ota_element_parser_reset(&s_parser, s_partition->size);
    ESP_LOGI(TAG, "Update started, writing to %s", s_partition->label);
    return ESP_OK;
}

static esp_err_t write_block(const uint8_t *block, uint16_t size)
{
    const uint8_t *image;
    size_t image_len;

    ESP_RETURN_ON_FALSE(s_writing, ESP_FAIL, TAG, "Data received without a started update");
    ESP_RETURN_ON_FALSE(ota_element_parser_feed(&s_parser, block, size, &image, &image_len),
                        ESP_FAIL, TAG, "Update file does not contain a valid firmware image");
    if (image_len == 0) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(esp_ota_write(s_ota_handle, image, image_len), TAG, "Failed to write firmware");

    uint8_t percent = (uint8_t)((uint64_t)s_parser.received * 100 / s_parser.image_size);
    if (percent >= s_logged_percent + 5) {
        s_logged_percent = percent;
        ESP_LOGI(TAG, "Update: %u%% (%" PRIu32 "/%" PRIu32 " bytes)", percent, s_parser.received, s_parser.image_size);
    }
    return ESP_OK;
}

/* Runs before the coordinator is told that the download succeeded, so a bad
 * image is reported to it as a failed update. */
static esp_err_t verify_download(void)
{
    if (s_verified) {
        return ESP_OK;
    }
    ESP_RETURN_ON_FALSE(s_writing && ota_element_parser_complete(&s_parser), ESP_FAIL, TAG, "Update is incomplete");

    // Checks the image and its signature against the running firmware's key.
    s_writing = false;      // esp_ota_end() releases the handle, also on failure
    ESP_RETURN_ON_ERROR(esp_ota_end(s_ota_handle), TAG, "Image rejected (damaged or not signed with our key)");

    esp_app_desc_t desc;
    ESP_RETURN_ON_ERROR(esp_ota_get_partition_description(s_partition, &desc), TAG, "No app description in image");
    ESP_RETURN_ON_FALSE(strncmp(desc.project_name, esp_app_get_description()->project_name,
                                sizeof(desc.project_name)) == 0,
                        ESP_FAIL, TAG, "Image is for another project: %.32s", desc.project_name);

    s_verified = true;
    ESP_LOGI(TAG, "Firmware %.32s received, signature OK", desc.version);
    return ESP_OK;
}

static void restart_timer_cb(void *arg)
{
    esp_restart();
}

static esp_err_t activate_download(void)
{
    ESP_RETURN_ON_ERROR(verify_download(), TAG, "Nothing to activate");
    ESP_RETURN_ON_ERROR(esp_ota_set_boot_partition(s_partition), TAG, "Failed to select the new firmware");

    ESP_LOGW(TAG, "Update installed, restarting");
    const esp_timer_create_args_t args = {
        .callback = restart_timer_cb,
        .name = "ota_restart",
    };
    esp_timer_handle_t timer;
    if (esp_timer_create(&args, &timer) != ESP_OK || esp_timer_start_once(timer, OTA_RESTART_DELAY_US) != ESP_OK) {
        esp_restart();
    }
    return ESP_OK;
}

esp_err_t zigbee_ota_handle_upgrade(const esp_zb_zcl_ota_upgrade_value_message_t *message)
{
    esp_err_t err = ESP_OK;

    if (message == NULL || message->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        err = ESP_FAIL;
    } else {
        switch (message->upgrade_status) {
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_START:
            err = begin_download();
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_RECEIVE:
            err = write_block(message->payload, message->payload_size);
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_CHECK:
            err = verify_download();
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_APPLY:
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_FINISH:
            err = activate_download();
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_ABORT:
            ESP_LOGW(TAG, "Update aborted; keeping the current firmware");
            discard_download();
            break;
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_SERVER_NOT_FOUND:
            ESP_LOGW(TAG, "Update server not found");
            break;
        default:
            ESP_LOGD(TAG, "Unhandled update status %d", message->upgrade_status);
            break;
        }
    }

    if (err != ESP_OK) {
        discard_download();
        // Always ESP_FAIL: the stack takes ESP_ERR_INVALID_STATE as "busy" and
        // ESP_ERR_NOT_FINISHED as "more images to come", and would wait forever.
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t zigbee_ota_handle_query_response(const esp_zb_zcl_ota_upgrade_query_image_resp_message_t *message)
{
    if (message == NULL || message->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        return ESP_FAIL;
    }
    if (message->query_status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGD(TAG, "No update offered (status 0x%02x)", message->query_status);
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Update offered: file version 0x%08" PRIx32 ", %" PRIu32 " bytes",
             message->file_version, message->image_size);
    ESP_RETURN_ON_FALSE(message->manufacturer_code == ZIGBEE_OTA_MANUFACTURER_CODE &&
                        message->image_type == ZIGBEE_OTA_IMAGE_TYPE,
                        ESP_FAIL, TAG, "Update refused: meant for another device");
    ESP_RETURN_ON_FALSE(message->file_version > running_file_version(),
                        ESP_FAIL, TAG, "Update refused: not newer than the running firmware");
    ESP_RETURN_ON_FALSE(!atomic_load(&s_pending_verify),
                        ESP_FAIL, TAG, "Update refused: the previous update is not confirmed yet");

    const esp_partition_t *partition = esp_ota_get_next_update_partition(NULL);
    ESP_RETURN_ON_FALSE(partition && message->image_size <= partition->size + OTA_FILE_OVERHEAD,
                        ESP_FAIL, TAG, "Update refused: too large");
    return ESP_OK;
}
